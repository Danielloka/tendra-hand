# Research log

Lab notebook for Tendra Hand. Newest entries at the top.

**Entry template**
```
## YYYY-MM-DD: Short title
**Goal:** what I wanted to find out / do
**Setup:** hardware, software versions, settings
**Result:** what happened (numbers, photos, plots)
**Conclusion / next:** what I learned and what to try next
```

## 2026-12-16: Spine core narrowed so the servo cable grommets fit
**Goal:** on a test print of the spine with a real HLS3606M, the cable grommet (and the cable leaving it) would not fit beside the spine's core (owner's photos, 2026-12-16).
**Setup:** `hardware/cad/forearm/forearm.py` (`GROM_CLR`, `SPINE_CORE`).
**Result:** the core kept only 0.5 mm (`CLR`) from the modelled 6 × 4 grommet, which is too little for the real rubber grommet plus FDM tolerance. New `GROM_CLR` = 1.5 mm: core |x| 4.25 → 3.25 (8.5 → 6.5 mm wide). Servos, tab pads, tab and plate screws unchanged; the gaps to the neighbouring pads were already 3.5 mm.
**Fusion "Forearm" updated and saved by the owner** (main bay and "Forearm test (no wrist)"): spine body swapped for the new STEP (19.6 → 16.2 cm³, same place); spine vs the 34 bodies around it in each bay: 0 overlap.
**Conclusion / next:** reprint the spine test section. If it is still tight, measure the grommet (width across the case, height along the shaft, how far it sticks out) and update `P.CABLE`.

## 2026-12-15: HLS horn is 2.5 mm taller than modelled; spool side 2.5 out
**Goal:** the owner found that the spool stack would not fit on a real HLS3606M: the aluminium horn sits higher than in the model.
**Setup:** owner's photo and caliper measurements of a real HLS3606M with its stock horn; `hardware/cad/forearm/params.py` (horn), `forearm.py`, `layout.py`, `wrist/wrist_params.py`, `wrist/wrist.py`.
**Result:**
- **The Ø7 collar is under the disc and the disc is on top:** case top → disc top is **5.8 mm** (measured), and the model had 3.3. The horn's top is flat, with only the stock M2.3 screw head on it.
- The owner considered thinning the spine and beams so the servos sit 2.5 mm further in. Claude found that the full 2.5 mm makes each horn disc (Ø18) hit the neighbouring case bottom by about 1.2 mm, because the columns interleave. **Owner's decision: just move the spool side 2.5 mm out.** The servos, spine and beams stay as they are, and the spools, idlers, lanes, covers and tip bearings move out 2.5 mm each side.
- Forearm bay **77.9 → 82.9** × 86.2. The fan's largest move is 46.4 (`DMAX_REF`, was 44.8), the tightest bend is R 18.7 (PTFE ≥ 15) and the fan gap is unchanged at 1.50. The spool hub's old recess for the upward hub became a pocket for the screw head only. Old printed spools still fit (their recess just stays empty).
- **Wrist:** the coupler, MR128 bearing, collar and lead screw moved 2.5 up. At the hard-stop corner (flex +52, dev −32), the carriage and nut then hit the collar by about 1.3 mm. Fix (owner): the carriage window moved 1.5 up (`ROD_BALL_Z` −70.5…−18.5, rod 42.05) and the coupler's head pocket went 2.6 → 2.0 (coupler 8.1 tall). Clearances: 0.82 carriage ↔ collar, 0.21 nut flange ↔ module top. Lead screw ~80 mm (was 82).
- **Checks:** tests pass (113). `check_bay`: no real clash. Besides the intended fits there are only the known fan sheath-on-sheath contacts (56 mm³ of mesh overlap) and a new 0.08 mm sliver where each fan sheath starts on the transition (1.5 mm³ for all 32, two faces meeting, not a collision). Wrist sweep: all 15 poses clear, stops OK, fan ≥ 1.46 mm from the drive parts.
- **Fusion "Forearm" updated (not saved):**
  - All 17 servo + spool sets (main bay + test bay): horn, hub, tensioner, centre screws and tip bearing replaced, the 4 drive pins 2.5 up.
  - The 64 idlers 2.5 out.
  - Frames, covers, bottom plate, transition and transition cover replaced in both bays.
  - The tendon and PTFE sketches redrawn from the code in both bays. They were still from before the columns moved 4 mm apart earlier the same day.
  - Both wrist drives replaced (28 parts at q = 0).
  - Fusion interference: main bay only the intended fits (dowels, centre screws, drive pins, pawl preload 1.4 mm³ per spool); wrist drives vs forearm top, frames, spine and transition: none.
  - The servo cables were not redrawn. They still run out through the notches but end 2.5 mm closer to the cover face.

**Conclusion / next:** measure bought parts before designing around a drawing; the HLS drawing doesn't show which way the horn sits.

## 2026-12-15: V1 hand firmware rewritten for the HLS3606M (0.5.0)
**Goal:** owner: rewrite the hand firmware for the Feetech HLS3606M servos, starting with 3 (index finger, IDs 1–3), ready for all 16 (and 18 with the wrist later), so it can be tested alongside the hardware build. Owner decisions: archive the old SCS0009 code, keep calibration in the ESP32's flash, and if the PC goes quiet, hold first and then relax.
**Setup:** env `hand_v1_servo`, `firmware/src/hand_v1/` + `src/hls_protocol.h` + `src/servo_ramp.h`; FE-URT on UART1 (TX 17 / RX 18) at 1 Mbps. Old firmware 0.4.0 is in `firmware/archive/scs0009_v1/` and has the git tag `fw-scs0009-v1-0.4.0`.
**Result:**
- How it drives the servos: the ESP32 plans a smooth (trapezoidal) ramp for every joint and sends all goals in one SYNC WRITE every 10 ms; between those writes it reads each servo's state block in turn (round robin).
- Safety:
  - torque off at boot
  - switching torque on holds the measured position
  - latched faults: servo error, ≥ 75 °C, self-reset, lost servo, supply out of range
  - torque reduced with heat from 60 °C
  - a current budget scales all torque limits
  - the watchdog holds, then relaxes
- Calibration is stored in NVS with a CRC.
- PC side: `RealHand` and `FakeEsp32` speak protocol 2.
- Tests: 1458 host test checks and the full pytest suite (457 passed) pass, and all 5 firmware envs build.
- An Opus safety review found two blockers, now fixed:
  1. **A `V` sent mid-move could overshoot the joint by about 63°.** Lowering the acceleration lengthens the braking distance, and the goal was only clamped to the servo's limits (0..4095). Now joint-space goals are clamped to the joint range + 4°, and `V` is refused while the joint moves.
  2. **`P`/`J` were accepted on uncalibrated joints.** With a wrong direction, "close" could hyperextend the finger. Now `P`/`J` need a zero and a confirmed direction (`C i dir`), and the joint must be inside its calibrated range.
- Other fixes from the review:
  - The relax mode now ends only on a motion command, and each joint is re-anchored where it is, so a poll no longer snaps it back at full torque.
  - `RealHand` turns the watchdog on when it connects (2 s, then a 3 s hold).
  - The servo-side acceleration now follows the ramp's.
  - The torque cap is 720 mA until an ammeter check: the 6.5 mA/unit was only confirmed against the servo's own current reading.
  - EEPROM is always locked again.
  - The supply budget is not stored in flash.
- A second review confirmed the fixes and found one new problem, now fixed: `K` (scale) on a holding joint could move it, because the goal clamp depends on the scale. `K` now only works while the joint is limp, and each joint's acceleration is capped to what the servo's own backstop can follow (254 units).
**Conclusion / next:** safe to flash for bring-up. Before tendons go on, run the three bench checks in the README (step 4):
1. Does writing a goal turn torque on?
2. Do the error bits stay quiet at a normal stall?
3. Real current at `T 520`, measured with an ammeter.

Later: wrist multi-turn support (servos 17/18), and the sim actuator strength (still SCS0009's).

## 2026-12-15: Forearm: top idler dowel holes closed
**Goal:** the owner marked the top idlers' dowel holes in Fusion: they were open on one side; make them closed for strength.
**Setup:** `forearm.py` `_ladder`. Each ladder is cut by a cylinder r 11.5 (`SPOOL_CUT_R` = cup r 10.5 + 1) around every spool axis. At the top level the idler dowel sits 12.43 mm from the spool axis, so its 2.95 hole broke into that cut by 0.54 mm (4 idlers: AL3 ext, AR3 flex, BL3 flex, BR3 ext), in all three walls.
**Result:** measured the spool's radius at each wall: inner wall r 8.5 (hub plate), middle r 10.5 (ratchet cup), outer r 8.5 (tensioner flange). The inner and outer walls now keep only `SPOOL_CUT_R_SIDE` = 9.5 (1 mm clear), so their holes are full rings with 1.46 mm of wall on the spool side. The middle wall can't close (the cup leaves 0.16 mm), so it stays a C, 2.3 mm open, still holding the 3 mm dowel. Probe: 92 of 96 wall holes are full rings. `check_bay frame_A frame_B` UNEXPECTED {} (only the dowel press fits), slide-on and tab-screw bench check clean, Fusion frames vs spools/idlers in the test bay: only the dowels. Frames 53.8 → 54.8 cm³. Both bays updated in Fusion (not saved).
**Conclusion / next:** reprint `frame_A` and `frame_B`.

## 2026-12-15: Guide channel for the tab beams

**Goal:** owner: "a shaft for the beam so it fits easily".
**Result:** two rails on each front wall's inner face, one each side of the beam (2 wide, 2.4 deep, 0.2 clearance per
side, 0.8 chamfer lead-in), from the bottom to just under the front exhaust slots (z 61.3). The beam drops into the
channel as the frame slides on, so its 3 screw holes line up with the front wall's. The rails start 0.4 past the
servo tab tips. Checks: the frame still slides on without touching anything, all 64 tab screws reachable,
`check_bay` frames clean, Fusion frames vs beams 0 overlaps (both bays). Fusion not saved yet.

## 2026-12-15: Tab beams separate; the servo block is built on the table

**Goal:** owner: how do I screw the servos to the frame? The gap is small and deep.
**Setup:** a straight driver (Ø3.2 shaft) and an M2 pan head (Ø3.8) swept along x from each of the 64 tab screws to
outside the bay (spools and idlers not yet on).
**Result:** the 32 inner-tab screws (spine) were reachable (~1 mm beside the neighbouring case, before the spools go
on). The 32 outer-tab screws were not: the idler ladders of the same printed frame stand right outside them (and
the lowest idler dowels). The README's "all tab screws are still reachable" was wrong. Fix (owner chose it): the
outer tab beam is its own part (`beam_A/B`): screw the 16 servos to the spine and both beams on the table, slide each
frame on from the front, and fix each beam with 3 × M2 × 8 through the front wall from outside (z 6.25 / 43.75 /
81.25, between the tab holes). Checks: on the table all 64 screws reachable (driver and head); a frame slid in 1 mm
steps over its 46 mm way touches no servo, spine, beam or cable; `check_bay` beams and frames: nothing unexpected.
Fusion "Forearm": new frames and the two beams in both bays, beams vs everything: 0 overlaps. Not saved yet.
M2 × 8 count 126 → 132. Easier servo swaps later too: take a frame off and every screw of that column is open.

## 2026-12-15: Control box parked; servo cables out through the side covers

**Goal:** owner: "remove it from Fusion and just add some holes in the side for the wires"; the splitters, URT-2 and
ESP32 go outside the forearm first (easy to reach and change), a clean box later.
**Result:** the bottom plate is plain again (no lugs, no cable slots; better for the fan too). Each side cover has a
notch at its bottom edge, 11 wide (a 10 mm plug passes) and 13.5 tall, closed by the bottom plate. The cables run out
at two heights (levels 0–1 at 3.5 mm above the plate, 2–3 at 10 mm), so no two in a layer cross. Cable left outside
the cover: 44 mm (AR3, BR3) to 109 mm (AL0, BL0). `check_bay` for cables, plate and covers: no unexpected
overlaps. Fusion "Forearm": control box removed from both bays, plate, covers and cables replaced; cables against
the printed parts in both bays: 0 overlaps. Not saved yet. `ebox.py` kept but parked (it still assumes the old plate).
**Note:** the notches are a low opening in the chimney; the cables fill part of it. If the fan's air short-circuits,
close the gaps with foam or tape.

## 2026-12-15: Control box in Fusion; Forearm saved (version 15)

**Goal:** the control box in the Fusion "Forearm" too, and save it (owner).
**Result:** version 14 (already saved, with the cable slab) was the base. `plate_bottom` in both bay copies replaced by
the one with the 4 corner lugs. New component "Control box (under forearm)" in "Forearm bay": `ebox_box`,
`ebox_tray_1..3` and blocks for the bought parts (14 splitters, URT-2, ESP32-S3, fan 4010). The same component is
also in "Forearm bay (test)", moved +20 cm with the test forearm (it first landed at the bay's origin). Clash check
in Fusion: 21 box bodies against 88 bay bodies and each other, 2058 pairs, 0 overlaps. Saved as version 15.
**Next:** measure a splitter, print `tray_1` to test the fit.

## 2026-12-15: Control box under the forearm (splitters, URT-2, ESP32)

**Goal:** a clean place for the servo bus and the controllers, as an add-on under the forearm (owner; option A:
stock SCS-Y4-2012 splitters).
**Setup:** splitter from the owner's photo: a ~17 × 20 mm board, 3 sockets in its plane (in/out facing ±x, servo
facing −y) and C+/C− pads for power; with plugs ~26 × 24 × 10. ESP32 65 × 28 × 14 (owner), URT-2 55.8 × 36.6 × 11.5
with M3 holes 48.8 × 28.8 (seller pages).
**Result:** `hardware/cad/forearm/ebox.py`: a box with the bottom plate's outline, 73.5 mm deep: a 7 mm cable deck
(first version had the level-1 splitters 3 mm under the plate's cable slots: no room for the cables to turn), then
open trays standing on corner legs: 6 + 6 + 2 splitters + URT-2, and the floor with the ESP32 bed and the fan
(moved from the plate: it blows through the electronics into the bay). Hangs on 4 new corner lugs under the bottom
plate. No overlaps between the printed parts and the bought-part blocks; bay check clean. Forearm with the box
~325 mm from the wrist centre (251 without). BOM: 14 splitters, 14 bus cables, 5 A fuses for the hand lines.
**Conclusion / next:** measure a splitter and print a tray to test the fit; Fusion; later maybe a custom bus board
(about 40 mm shorter box).

## 2026-12-15: Servo cables in the forearm; columns 4 mm apart

**Goal:** make room for the HLS3606M cables (owner measured a servo) and plan the bus wiring.
**Setup:** grommet on the shaft end, 6 wide × 4 tall, sticks out 4, lower edge 5 above the case bottom; flat cable
5 × 2, 150 mm, then a plug into an SCS-Y4-2012 splitter (3 ports, ~25 × 25 × 10). The model had assumed the exit at
the long end.
**Result:**
- With the grommet in the servo model, **all 16 collided with the spine** (~42 mm³ each): the shaft ends point to
  the middle, 0.5 mm from the spine. Beside the spine there were only ~53 mm² per side for 8 cables (~80 mm²).
- Fix (owner chose stock splitters over a spine PCB): the two columns **4 mm further apart each** (`SHAFT_Y`
  11.5 → 15.5, bay 77.9 × 78.2 → **77.9 × 86.2**), a cable slab between them, the spine = core + tab pads, the cables
  in two layers to slots in the bottom plate beside the fan. Sheath fan: largest move 41.7 → 44.8 mm with the same
  62 mm height and 51.5° tilt (same friction); smallest gap 1.50, bends ≥ R 18.8. Tests pass (451).
- Cable left below the bottom plate: **39 mm** (top servos) to 117 mm. The splitters go in a box right under it.
- `check_bay`: cables clear everything (bottom plate slot corners reduced to r 0.5). Sheath fan: light sheath-on-sheath
  contact grows from 27 to **33 pairs** (100 → 119 mm³ of mesh overlap; it was known and accepted). Re-searching the
  assignment gave a bigger plan gap (1.62) but twice the 3D contact and a 46.5 mm move, so the old assignment stays.
- **Power:** all servos on one 3-wire bus draw up to ~17 A at stall (1.1 A each; ~13 A at the 75 % cap). The URT-2,
  its plug and the splitters' 3-pin plugs take ~3 A. So: URT-2 carries **signal + GND only** (V pin out of its
  plug), and 5 V goes into the **middle splitter** of each 8-servo line (≤ ~4 servos per link: ~3.3 A at the cap),
  each line fused at **5 A**. Bench supply 5 V / 3 A only for a few servos; the hand needs 5–6 V ≥ 15 A.
**Conclusion / next:** the bottom box: 14 splitters, URT-2, ESP32, 2 fuses, power input, air in for the fan.
**Fusion "Forearm" updated** (main bay and "Forearm test (no wrist)"; not saved yet): the 8 printed parts and the
17 servo bodies swapped for the new STEPs, the 16 servo units and 32 idlers moved 4 mm outward, a new component
"Servo cables (16)" in each bay (0 overlap with the printed parts). A STEP import of the cables timed out the
Fusion connection and rolled back the whole script; built from boxes in Fusion instead, one part per call.

## 2026-12-15: Spool lock-screw holes widened for M2

**Goal:** the M2 lock screw that joins the hub and the tensioner did not fit its holes on the printed spool (owner).
**Result:** in `hardware/cad/forearm/params.py` the pilot in the hub post went from **1.6 to 1.8 mm** (the same as
`spool_ratchet_v0.py`, where the owner had already found 1.6 too small) and the clearance through the tensioner's hat
from **2.4 to 2.6 mm** (FDM holes print ~0.1-0.2 mm undersize). Post wall 1.5 -> 1.4 mm (limit 1.0); all spool checks
pass. Regenerated `out/parts`, `out/spool_unit` and the `print/forearm/spool_test` plate.
**Conclusion / next:** reprint the hub and tensioner and check that the screw goes in snug but without force.
**Fusion "Forearm" updated and saved**: the body of all 17 hub and 17 tensioner components swapped for the new
STEPs (holes measured in Fusion: 1.8 / 2.6 mm).

## 2026-12-14: Forearm back to MR63ZZ idlers; one M2 screw for the whole bay

**Goal:** apply the BOM merges in the CAD (owner).
**Result:**
- **Screws:** the plan was M2.5 → M3 for the bay's 14 plate and 12 side-cover screws, but an M3 pilot (Ø 2.5) would
  leave **0.25 mm** of wall in the 3 mm front walls and next to the ladder ends. They are now **M2 × 8 self-tapping**,
  the same screw as the servo tabs (0.7 mm of wall, more than the M2.5 had): 94 identical screws in the bay.
  Fan screws M3 × 14 self-tapping → M3 × 16 socket head from the M3 kit.
- **Thumb `cmc_rot` idlers stay MR63ZZ** (owner), and the forearm's 32 fixed 2 mm aluminium turning rods
  (2026-12-10) became **MR63ZZ idlers on 3 × 6 mm steel dowels** again: ~2 % friction loss instead of ~27 %, one
  idler bearing for the whole hand (34). Lane slots 2.4 → 3.1 mm, bay 4 mm taller (forearm 247 → 251 mm).
- `check_bay.py` found 4 dowels touching a spool's ratchet cup (0.14 mm³): the old idler rows (26.5) were set for
  the r 6.5 spool; with r 5 the idlers under a spool sit near the shaft height. `ROW0` is now a formula
  (dowel ≥ 0.3 mm from the cup) = **27.0**; the fan's reference move `DMAX_REF` 41.4 → 41.8. Fan gap still 1.50,
  bend R ≥ 18.6. At stall an idler carries 166 N (MR63ZZ C0 ~180 N; 125 N at the 75 % torque cap), dowel 64 MPa.
- **Fusion "Forearm" updated** (main assembly and "Forearm test (no wrist)"; not saved): the 8 printed bay parts
  re-imported, the 16 servo + spool units 4 mm lower, the 32 rods replaced by one component "Idler MR63ZZ + dowel
  3x6" placed 32 times. Fusion interference: only the intended fits (dowels in the frames, centre screw in the
  shaft, ratchet teeth).
- **Transition STL fix:** its print STL had a stray triangle fan to (0, 0, 0): the straight tube holes in the lane plate
  ended 0.01 above the plate top, leaving a crescent face OCCT meshed wrongly. They now end flush with the top,
  where the angled chords start (`np.interp` clamps the chords' intended start 1 mm lower to the plate top). One
  body, clean mesh, no tube overlap.
- **Thumb `cmc_flex` already on MR84ZZ** in Fusion ("Forearm" → Palm v2): "Thumb rotate" has two Ø 8.1 × 2.9 seats
  on the cmc_flex axis, "Thumb end" two Ø 3.96 × 2.9 stubs (0.3 mm side clearance). Nothing to change.
- **No DIP linkage pins** (owner): the fingers use only printed pins and bearings; dropped from the BOM.
- Palm cover: no check needed (owner: screw counts are estimates; the 150 pack of M2 × 8 covers it). DIP linkage
  is printed, with printed pins. **All BOM merges are done.**
- **Fusion "Forearm" tidied** (owner): groups "Forearm bay" (8 printed parts, "Servo + spool units (16)", "Turning
  idlers (32)"), "Wrist (lead screws)" (Cardan joint, Palm side, Drive R / L, Sheaths (24)), "Forearm test (no
  wrist)" (same, marked "(test)"), "Old parts (not used)"; every "Body1" / STEP-import name replaced by the part's
  name. Palm v2 (fingers and thumb) removed from this design by the owner: not needed here.
- **Transition shell: one clean profile** (owner: the 11 fitted sections looked lumpy, ruled or smooth). The front
  and back walls now rise straight from the bay, bend once (R 40, `SHELL_BEND_R`) and taper in one straight line to
  the wrist; `shell_sections()` finds the lowest bend that keeps every tube 0.5 mm (`SHELL_MARGIN`) from the inner
  face (measured on the built shell: 0.50). Sides: one straight taper. Valid, one body, clean STL. `check_bay.py`
  not run (owner: skip; it took > 25 min with curved walls). In Fusion: transition + cover replaced, tendon and PTFE
  tube sketches redrawn from the code (spool -> idler -> sheath).
- **Side plugs fastened** (rigid wrist spacer): the modules' foot screws had no holes in the lane plate (3 mm, too thin
  for an M3 insert), so nothing held the plugs (nor the real modules). Now each plug has an L-shaped lip, 2 mm proud
  of the shell, lapping over it to |y| 21 and hugging its taper (locates the plug), with the shell's vent slots cut
  through it; 4 x M2 x 8 self-tapping per plug through the lip into Ø5 bosses inside the transition (y ±18, just
  above the lane plate and just under the flange, clear of the vents). The low bosses dip 0.3 into the plate (tangent
  broke the STEP). Plugs and transition valid, one body each, no clashes (rigid_spacer.py). **Open:** the real
  wrist modules still have no anchor for their foot screws.
- **Side plugs made flush** (owner: "more smooth and clean"): the proud 2 mm lip is gone. The shell has a 1.2 mm deep
  rebate beside each opening (|y| 15..20, lane plate to the top); the plug's outer wall and its two lips follow the
  shell's outer loft exactly (same envelope, `FA.shell_envelope`), the lips lie in the rebates, so outside it is one
  smooth surface with a seam. Screws now at y ±17.5 into Ø4.4 bosses 5.5 long. Plugs 14.6 g, valid, one body, no
  clashes, zero overlap with the transition.
- **Wrist modules fastened like the plugs** (owner: "fix the foot screws for the real wrist modules"): the 2 M3 foot
  screws per module had no anchor (3 mm lane plate, no insert), their heads hit the module's own outer wall at
  x 34.3, and the servo shelf 11.5 mm above the foot left no room for a driver. Removed. The module now has the
  plug's lips (`forearm.side_lips`, shared) in the same rebates, with the same 4 x M2 x 8 per side from outside, and
  its outer wall is trimmed flush with the tapered shell (it stood up to 0.4 mm proud low down). Clear of the
  forearm top, the sheaths and every bay part; wrist sweep still clear, module ↔ tube gap 2.51. BOM: M3 30 → 26.
  module_L's 5 slivers (< 0.2 mm3, left by the flange sweep cuts; already in the old file) are now dropped.
- **Transition side vents** (owner: more spacing, one more): 3 slots on each side of each opening at |y| 17.5 / 23 /
  28.5 (pitch 5.5, was 4.5), 45 / 35 / 13 mm long (the shell narrows in y toward the top, so the outer ones end
  1.5 before the corner round). The old 11 per wall lay mostly in the opening: 2 working slots per side, now 3.
- **Spool without the long M2.3 screw** (owner: "use Feetech's own screw"): the horn goes on the shaft with the
  servo's stock M2.3 x 5, as Feetech intends; the hub has a pocket for its head (Ø 4.6 x 1.9) and stays keyed on its
  4 set-screw pins; the side cover's tip bearing keeps it from lifting (0.5 at most, the pins reach 3 into it). One
  M2 x 8 self-tapping through the hat's roof into a Ø1.6 pilot in the post top (7.2 in the post, 1.5 wall) locks
  the tensioner, same snug / quarter-turn behaviour as before. Screws on the horn not used: they sit under the
  flexor groove and the flange, where a head would block the strand. Checks: 3.2 solid between the horn screw's
  pocket and the pilot, anchor tunnel 0.8 from the pocket, no hub/tensioner clash. BOM: M2.3 x 20 gone (it was a
  rare JIS size), M2 x 8 110 -> 126. Fusion "Forearm": hub, tensioner and screws replaced in all 17 spool sets.

## 2026-12-14: Decision: fewer different bought parts (BOM)

**Goal:** owner: a shopping list that is easy to build from, with as few different parts as possible.
**Result:** `hardware/BOM.md` rewritten (pictures, shop links, totals). Found in Fusion "Palm v2": every finger and
thumb joint has 2 × Ø 8.1 bearing seats and a Ø 3.96 axle; the owner confirmed: all of them use **MR84ZZ 4 × 8 × 3**
on **printed axles**, except the thumb rotation (6700ZZ). Owner's merges: thumb `cmc_rot` idlers MR63ZZ → MR84ZZ;
all small pins 2 mm (DIP linkage 1.5 → 2); screws only M2 and M3 (forearm M2.5 → M3). Exceptions that stay: the
spool centre screw is **M2.3** (HLS shaft thread), and M4 × 8 set screws as the 4 mm axles of the wrist cardan and
the idlers. Result: 3 bearing types (44 MR84ZZ, 18 MR128ZZ, 2 6700ZZ), one rod stock, ~38 different parts, ≈ $740
(≈ $400 with sponsored servos) + $300–370 for the touch fingertips.
**Next:** the CAD changes listed in `hardware/BOM.md` ("Design changes these merges need").

## 2026-12-13: Rigid wrist spacer, to test the hand and forearm without the wrist

The owner wanted a copy of the Fusion "Forearm" design without the wrist, to test with. The palm can't bolt to the
forearm directly: the forearm's 4 holes at (±9.5, ±19.5), z −68 (wrist frame) are for the wrist's forearm top; the palm
bolts 80 mm higher, at (±23.4, ±8) on the wrist's lug tops. So `hardware/cad/wrist/rigid_spacer.py` makes a stand-in
for the whole wrist, locked straight: the same comb plate and inserts below (insert bosses, the inserts are longer
than the 4 mm plate), a hollow column the 32 sheaths run straight through (threading windows), the flange's clamp
pocket and the palm inserts on top (palm exactly where the wrist holds it at q = 0), plus two side plugs that close the
transition's module openings (held by the modules' foot screws). Same clamp plates. Checked: valid, no clash with the
bay, palm, clamp stack (only its intended press fit) or the q = 0 sheaths. In Fusion: component "Forearm test (no
wrist)", a copy of everything but the wrist, 200 mm to the side. Also removed the cable wrist's 4 leftover tendons and
tubes from the original's sketches. Later the owner put **Palm v2** (the 2026-12-04 palm: M3 at (±19, −7.5 / +7), 16 × 16 window) on the
test copy, so the spacer's top was redone for it directly in Fusion (pocket filled, Palm v2's window and inserts cut;
palm centred on the wrist axis): `wrist_spacer_palm_v2`, exported from Fusion.

## 2026-12-13: Wrist: lead-screw rod drive, slim like 1X (cable wrist saved as tag `wrist-tray-deck-v1`)

Owner: "almost every other hand's wrist doesn't seem visible; 1X's is super slim. The fingers have max 12 N, so the
wrist needn't handle much." Options shown (bigger motor, linear actuators, lead screws, keep cables); owner chose
**A: lead screws**, then asked why the actuators had to be 105 mm (they don't: stroke vs. lever trade-off brought
them to ~82 mm), and chose **"corners under the wrist"** for their place.

Design (`hardware/cad/wrist/`):
- Each wrist HLS3606M (17/18) lies across the forearm right under the joint (shaft up at x ±25.5, top z −102, case
  inward), in the gap between the front and back halves of the hand's sheath fan (≥ 1.2 mm from every sheath). It
  turns a **T8 lead-8 screw** (82 mm) directly: coupler on the horn (torque only), MR128ZZ in the module's bearing
  plate takes the push, a collar on top. A brass flange nut moves a carriage; an **M3 ball link** on the carriage
  and a printed **U-joint** at the palm's front corner join them with an M3 threaded rod.
- Both nuts the same way = flex, opposite = dev (like the cable wrist, without strands, pulleys or crossings).
  Nut 64 N continuous / 153 N at a 60 % torque limit (η 0.55). Everyday range (±30° / −15…+10°): flex ≥ 1.23 / 2.96
  N·m, dev ≥ 3.73 N·m; ≥ 60°/s flex, ≥ 25°/s dev; ~6 screw turns over the range (home straight at power-up).
- The kinematics model the U-joint exactly (pin 2 sits 4.5 mm below pin 1; the rod runs from pin 2).
- **Lesson:** the first grip point (27, −12, +4) passed every numeric check but the CAD found the rod head 3.5 mm
  inside the flex lug's bearing boss at full extension: with deviation the palm swings sideways over the ball and
  the rod leans in up to 44°. Searched again with the lug as an obstacle: **(±31.5, −14, 0)** with a slimmer Ø5.5
  M3 head boss keeps ≥ 1.0 mm. Price: the flex lever shrinks at the far corners of the hard-stop rectangle (0.37 N·m
  continuous there, was a 0.6 target; ~1.4 N·m peak still moves the hand). Gain: **no firmware envelope needed**
  any more, nothing collides anywhere up to the hard stops.
- The module's carriage guide strip had to stop at z −28 (the rod heads dip to −25.4 above it when flexed); the
  carriage's flat back face on the full-height back wall keeps it from turning.

Forearm: the wrist servos left the bay (slots AW/BW gone), so the bay is 117 mm tall again and the forearm is
**247 mm** from the wrist centre to the bottom (was 260). The transition is open at its sides for the two actuator
modules (their outer walls close it) and has a post on the lane plate for the servos' inner tabs.

Checks: 101 CAD tests pass (new rod-drive tests in `test_wrist.py`, `test_fan_leaves_room_for_the_wrist_servos`);
`wrist.py`: all parts valid, 15 poses up to the hard stops interference-free (rods, U-joints, carriages, modules,
servos, palm chassis), stops OK, sanity OK, fan gaps ≥ 1.17 mm.

## 2026-12-13: Forearm top split into an open tray and a deck plate (assembly access)

Owner asked how the wrist is actually assembled and knotted. Measured it: everything that has to be touched inside
the forearm-top box (bearing pockets, tracks, knot pits) sat under the one-piece top deck, reachable only through
the 13.5 mm front-cover opening; the back corners were 30–43 mm deep and 6–12 mm below its lip. Not buildable.
The set-screw access check from earlier only covered the screws, not the hands-in steps.

Fix (owner chose it over front + back covers): the deck is a separate plate (`forearm_deck`, PA-CF or PETG) that
the dev lugs bolt to, held by 4 countersunk M3 × 8 into inserts in four corner posts; the frame is an open tray.
The joint is in compression (the tendons pull the palm onto the cardan and the deck), so the screws only locate.
The front cover now has 2 screws (one per front post, below the deck inserts). Checked: nothing of the tray lies
above any knot pit or bearing pocket; all 19 poses clear. New assembly order in `hardware/cad/wrist/README.md`:
top half held ~3 cm above the tray, knot first at the dead end, over the pulley, crossing, down the sheath; lower
and screw the deck; tie at the ratchet spool and tension there.

## 2026-12-13: Wrist tensioned at the servos (ratchet spool), fixed dead ends

Owner: no need to tension the tendons in the wrist; that can be done at the motors with the ratchet tensioner.
The ratchet doesn't fit on the r 3.5 wrist drum (it needs r ≥ ~4.75), so servos 17/18 now carry the hand's
ratchet spool (r 5). Owner chose this knowing the cost (asked with the numbers):

- Continuous wrist torque −30 % (bigger spool): flex 1.37 N·m straight, ≥ 1.04 everyday, 0.72 worst in the
  envelope. The everyday continuous target went from 1.3 to 1.0 N·m with this decision.
- Peak unchanged: the wrist servos' torque limit goes from 55 to 78 % of stall, which gives the same 92 N on the
  0.4 mm line (safety factor ~2): 4.27 N·m straight, ≥ 3.26 everyday, 2.24 worst.
- 43 % faster (flex 111°/s), spool travel ±461°.
- One spool design for all 18 servos; the `wrist_drum` part is gone.

The dead ends became fixed anchors: open-top slot, push-in 2 mm pin, a 0.9 mm hole through a 2 mm solid bridge
and an open-top knot pit (2.8 × 3, 1.3 deep) behind it. The 4 printed sliders, 4 M2 × 10 screws and 4 M2 nuts are
gone. Tests: the knot can't pass the hole, it fits the pit, the pit stays inside the block, the wrist spool = the
hand spool. The firmware has no wrist servos yet; when it gets them, set the 78 % limit on 17/18.

## 2026-12-13: Wrist 12 mm shorter, knot pockets, and checked for real assembly

Owner marked the forearm-top box (frame between the wrist joint and the bay) and asked for it shorter, for a hole
to thread each tendon through and knot it so it cannot pull back, and to "make sure it will work irl".

- **Shorter:** stops z −62 → −50, comb −76 → −64. The box is 41.5 mm tall (53.5 before, 61.5 this morning); the
  forearm is 260 mm (280 this morning). What sets the height is the free span of the 32 finger tubes from the
  palm's clamp down to the comb. Inside the firmware's working envelope they still bend at R ≥ 15; only at the
  corners of the hard-stop rectangle, which the wrist reaches only unpowered and without load, do they reach R 12.
  The tests now require R ≥ 15 in the envelope and ≥ 12 at the hard stops, and the rail/ring margins 0.3 mm in the
  envelope and ≥ 0 at the hard stops. Strand tilt at the stops is now up to 12–13° (live) and 17.5° (dead leg,
  inside its bell): fine for bare line over a bearing.
- **Knots:** each dead end goes through a 0.9 mm hole in its slider and ends in a stopper knot in a Ø2.6 × 2 mm
  pocket; the wrist drums' 0.8 mm anchor holes got Ø2.2 × 1.5 pockets. Knot: triple overhand (~Ø1.8 in 0.4 mm
  UHMWPE), tail melted into a ball. Fallback: a 5 mm piece of 2 mm pin as a toggle.
- **Real assembly (checked with shapely ray tests):** 4 of the 8 idler axles could not be reached at all. Fix: two
  exits moved ((22, 5) → (22, −0.5), (26, −5) → (26, 2.2)), and each idler gets a Ø3.4 access hole along its axle to
  the outside (`IDLER_ACCESS`, 0.3–14 mm long); no hole crosses another idler, track, strand hole or screw. The
  slider's M2 screw went under the strand (it sat in the path of one access hole), its nut slides in from the side.
  The dead ends are open-top slots now (lay the strand in instead of threading it blind round a corner), with the
  2 mm pin pushed in afterwards: from outside the side wall, or for the back-right corner from the box's middle.
  The front cover had 4 screw holes with nothing behind them: two corner posts with M3 inserts added.
- New CAD check `check_bought`: idlers, axles, pins, sliders, M2 screws and nuts at q = 0 against each other and
  the frame.
- Open: bend one PTFE tube round a 24 mm rod before printing (R 12 must not kink); re-tension after the knots settle.

## 2026-12-13: Wrist: fewer kinds of parts, no sensors, 8 mm shorter

- **Owner's request:** remove the angle sensors for now; use only bearings the hand already uses (MR84ZZ 4 × 8 × 3,
  and the thumb's MR63ZZ; the forearm's MR128ZZ and the thumb's 6700ZZ were not needed); 2 mm aluminium pins for
  small pins; screws, bolts and inserts are fine; as slim and short as possible.
- **Bearings:**
  - Cardan: 684ZZ → MR84ZZ, still in the lugs but pressed in from the inner face onto a 2 mm shoulder.
  - Axles: M4 × 8 set screws in M4 inserts in the ring, driven in from outside through a key hole in each lug.
    A 0.45 mm printed spacer on the ring touches only the inner race, so no shim washers.
  - Why not bearings in the ring: the dev bosses are cut flat at z 4.5, which would leave a 0.45 mm wall over the
    seat.
- **Tackle pulley:** the polished 3 mm dowel and 8 washers became an MR84ZZ pulley on an M4 × 8 set screw.
  - Friction: the tackle loss drops from ~13 % to 2 %. The wrist's efficiency rises from 0.69 to 0.78, and flex
    torque rises 13 %: 1.96 N·m straight, ≥ 1.50 in the everyday range, 1.06 at the worst envelope corner.
  - The line bends round D/d 20 instead of 7.5.
  - The legs now leave 4.2 mm either side of the pulley centre (was 1.7). At first the strand passed the ring by
    only 0.31 mm, so the pulley moved out from x 26 to 26.5 (gap 0.71 mm). The forearm ends were kept in place, with
    STOP_IN (4.5, 1.5) and DEAD_IN (0.5, 8.5).
  - The loop now only ever slackens (−1.13…0 mm).
- **Small parts:**
  - Stop pins and dead-end turning pins are 2 mm aluminium.
  - The crossing idlers are MR63ZZ on M3 × 6 set screws.
  - Every axle is a headless set screw, flush with its part, so nothing sticks out of the lugs, forks or rails.
- **Width:** palm lugs x ±30.7 (was ±30.5).
- **Sensors removed:** MT6701 boards, magnets and posts are gone, so the wrist must be homed straight at power-up.
  The palm's heel keep-out shrank from r 29.5 to 25.5, since the bare back lug reaches r 24.4. That leaves more palm
  material near the wrist.
- **Shorter:** the stops (−70 → −62) and the comb (−84 → −76) moved up 8 mm.
  - Wrist centre to forearm bottom: 280 → 272 mm.
  - The tubes' tightest bend at the corners is now R 16.0 (limit 15, was 18.6).
  - The strand tilt at the stop is 9.4° (limit 10).
  - At 10 mm the bend would be R 15.4 with no margin, so 8 was chosen.
- **Checks:** all parts valid; all 19 poses clear with the rebuilt palm; stops OK; 103 CAD tests pass.
- **Open:**
  - At peak torque the pulleys take ~185 N, near the MR84's static rating (~250 N, estimate). The crossing MR63s
    take ~130 N, above their ~90 N rating. Fine for short peaks.
  - Set screws run on their thread in the bearing bores: check for play.
  - The forearm's collision check (`check_bay`) was not re-run: the bay geometry is unchanged in its own frame and
    only moved 8 mm.

## 2026-12-13: Wrist dead-end slider modelled

- **What:** the tension slider at each wrist dead end is now a real printed part (`dead_slider`, print 4, 0.5 g in all),
  with its M2 screw and nut as bought parts in the assembly.
- **How it works:** the dead leg comes down its hole, turns 90° under the 2 mm rod and runs through the slider's lower
  hole (Ø0.9). It is knotted in a recess on the slider's wall side. An M2 × 10 from outside the wall runs 3.5 mm above
  the strand through a hex nut dropped into a slot in the slider's top. Turning the screw pulls the slider (and the
  strand) toward the wall: 4.4–5.8 mm of take-up. The pocket stops the slider turning.
- **Changes:** the slider grew from 3.6 × 4 × 5 (a 4 mm hex nut could not fit) to 5.2 × 4 × 6.7. It now sits
  1.3 mm above the stop block's top. The screw moved up 3.5 mm so the nut clears the strand. The strand may angle in
  x from its hole to the slider centre (wider channel). The screw is M2 × 10, not M2 × 16: a 16 would hit the rod
  when the slider is at the wall.
- **Checks:** the slider fits its pocket at both ends of travel. All 19 poses are clear and the stops are OK. A new
  test checks that the screw reaches ≥ 1 mm into the nut at full slack and never reaches the pocket start.
  103 CAD tests pass.
- **Open:** at the 5.8 mm corner (back-right), full slack leaves only ~1.2 mm of the nut engaged (3 threads). Start
  with the slider part-way in.

## 2026-12-11: Wrist servos 17/18 in the bay; strands cross over bearings in the wrist frame

**What:** finished the cable wrist's other end. The two wrist HLS3606M now sit in the hand-servo bay as slots
`AW` / `BW`: one more right-hand slot per column, 12.5 mm under the lowest left servo, with the outermost sheath
row. Each carries a plain two-groove drum (r 3.5, `forearm/parts.wrist_drum`).

**Decisions (owner, 2026-12-11):**
- **Plain drum + screw adjusters**, not the ratchet: a ratchet tensioner needs r ≥ ~4.75 mm, which would cost
  30 % of the wrist torque. Each dead end now goes under a 2 mm rod to a slider with a captive M2 nut. An M2 screw
  from outside the frame wall pulls the slider: 4.4–5.8 mm of take-up per corner.
- **Crossing over bearings in the wrist frame:** a servo pulls two diagonal corners, but both its strands leave
  on one side of the arm. So under each live stop the strand runs bare over two MR63ZZ: idler 1 is the stop
  itself, so the loop maths is unchanged; then a straight track; idler 2 turns it down into its sheath. The
  diagonal tracks run along the front and back walls. The back-right corner pulls its outer tackle leg so the two
  +x tracks stay 4 mm apart.

**Cost:**
- The wrist comb moved 8 mm down (−76 → −84; frame bottom −88).
- Efficiency fell 0.72 → 0.69 (2 × 0.98 for the bearings). Flex is 1.74 / 3.83 N·m straight and ≥ 1.33 / 2.94
  everyday (target 1.3 / 2.5).
- Bay 77.9 × 82.4 × 130 mm (was 77.9 × 77.2 × 117).
- Forearm 280 mm from the wrist centre (was 259).

**Fan:** the 4 wrist sheaths join the shared S-profile ribbon as fixed lanes. Their lane ↔ corner order was
chosen so they never cross each other.

**Assignment, re-searched for the 9 × 4 comb:**
- The old one now crossed (gap 0), and the search function had a broadcasting bug (fixed).
- Each column alone still reaches 1.84 mm. The best pairing of both columns' top candidates (300 or 2000, same
  answer) gives **1.50 mm**: two ring/middle tubes press ~0.5 mm into each other at one height.
- Accepted for now. If they bind on the print, use a 2.8 mm comb pitch or slimmer tubes in the fan.
- `DMAX_REF` is 41.4 (was 38.6); the top arc is R ≈ 40 and the smallest bend 18.6 mm.

**Checks:**
- Wrist CAD: 19 poses clear, stops and sanity OK.
- `test_wrist.py` 17 passed. New `test_crossings` checks the exits, the track spacing and the rails vs the
  bundle up to the hard stops; a dead-end take-up test checks the adjusters.
- New `test_forearm_layout.py`: 18 slots, 36 unique lanes, wrist lanes = wrist exits, fan gap and bends, column
  split.
- Bay parts all valid single solids.

**Open:**
- The dead-end sliders aren't modelled as parts.
- The firmware envelope and the 55 % torque limit for 17/18.
- Measure the fan tube pairs on a print.

## 2026-12-11: Wrist: cable drive (2 servos in the bay, 2:1 tackle), flat 9 × 4 bundle, slim joint

**Goal (owner):** the wrist was messy and far too big (80 × 87 mm forearm top with gears, cranks and rods); make it
slim like 1X NEO / Optimus so the hand has room to work. Owner chose: cable drive with the 2 wrist servos moved into
the hand-servo bay (servos 17/18), keep 2 servos, tubes through the middle, then the 2:1 tackle (option B).

**Setup:** `hardware/cad/wrist/` (`wrist_params.py`, `kinematics.py`, `wrist.py` rewritten), `hardware/cad/palm/`
(9 × 4 grid, `choose_thumb`, `HEEL_ZONES`, bolts on the lug tops), tests `test_wrist.py` (17) and
`test_palm_routing.py` (11). The old gear drive is in git (01d5b0c); its last uncommitted state (involute teeth, re-pack) was not committed.

**Result:**
- Palm: a flat 9 × 4 sheath grid (flat = less length change in flexion). 8 × 4 could not fit the thumb's steel guides;
  9 × 4 with the thumb in column 8 + the back row (exhaustive branch-and-bound search, PTFE runs may not turn back
  upward): 0 clashes, 0 touches (worst gap +0.18 mm). Clamp top lowered 13 → 9.5 so the joint sits closer.
- Drive: four diagonal strands; servo R = front-right + back-left, L = front-left + back-right (same way = flex,
  opposite = dev). Each strand: sheath to a stop in the forearm top, up round a polished 3 mm dowel on a fork of the
  palm flex lug, back down to a dead end (2:1 tackle). Spool r 3.5.
- First quote (1.34 N·m flex) was too optimistic: it ignored sheath friction (~17 %) and the cos-law loss of lever
  toward the stops (strands act like cranks). Real numbers led to the tackle: flex 1.81 / 3.98 N·m (rated / torque
  limit 55 %) straight, ≥ 1.39 / 3.06 in ±30° / −15…+10°, speed 78°/s flex, 41°/s dev.
- Geometry search (anchor height, stop insets for the live leg and the dead end, anchor x): the loop length change
  doubles with the tackle; stops 4 mm in and anchors at z 0 keep it at −0.8…+0.06 mm. At the rectangle corners
  (full flex + full dev) the palm corner swings over the bundle and the strands cut across the ring, whatever the
  geometry. Like a human wrist, the firmware keeps the pose in a superellipse envelope (p 3, corners ±41.3° /
  −25.4° / +17.5°); hard stops stay rectangular, printed parts are checked over the whole rectangle. With anchors
  at x ±26: strand–ring ≥ 0.72 mm, strand–bundle ≥ 4.7 mm; worst flex torque in the envelope 0.98 / 2.16 N·m.
- Strands leave the dowel up to ±48° front/back and ±32° sideways (palm frame): fan-shaped fork slot, flared cheeks,
  stainless M3 washers on the dowel so a sideways strand rubs steel, not plastic.
- A spool turns ~1.8 turns over the range, so the HLS single-turn angle can't give the pose at power-up: MT6701 +
  magnet on the flex pin and on the dev pin.
- Size: joint ~61 × 47 mm, forearm top 59 × 50 mm (was 80 × 87).
- CAD check (`wrist.py`): all parts valid; all clear at all 19 poses (15 grid + 4 envelope corners), strands included; stops and sanity OK. The dev lug tops are notched where the
  palm heel passes at the flex stops. Tests: `test_wrist.py` 17, palm 11, all `hardware/cad/tests` 97 pass.

**Conclusion / next:** the wrist is now only a joint. Next: the bay gets servos 17/18 (one more level, r 3.5 hubs)
and the four wrist sheaths from the frame bottom (x ±22, y ±9.3) to their lanes; then the firmware envelope and the
55 % torque limit. To test on the bench: sheath and dowel friction (μ estimates), line wear on the 3 mm dowel.

## 2026-12-11: Forearm: shorter sheath fan, forearm 277 → 259 mm

**Goal (owner):** shrink the transition between the hand-servo bay and the wrist.

**Setup:** `hardware/cad/forearm/layout.py` (`fan_reference`, `fan_profile`, `FAN_H`, `FAN_R_LOW`, `FAN_THETA`),
rebuilt with `forearm.py`, checked with `check_bay.py`. Owner chose R 20 for the low arc (over the PTFE minimum 15).

**Result:**
- The transition is mostly the sheath fan: 80 mm, two tangent R 51 arcs. Its top 30 mm lies inside the wrist frame,
  boxed in by the drive (funnel margin −0.5 mm), so only the lower part could change.
- Capstan friction depends on the total angle turned, not the radius. New shared profile: R 20 arc just above the
  lane plate, a straight piece at 51.5°, then an R ≈ 45 arc up to the comb: the same largest tilt (51.5°, so the
  same total wrap and friction) in **62 mm**. Funnel margin unchanged (−0.5), plan-view paths unchanged, so the
  closest pair is still 1.84 mm and the assignment stays. Bend R ≈ 20 (18.7 on the 41-point check polyline).
- Forearm wrist centre → bottom **259 mm** (was 277; human ~260). Transition inside 28 mm tall, front window
  44 × 24: the screws are reached with a short-arm L key (15–18 mm). All parts valid, one solid each.
- Cost: the tendon presses harder on the tube wall in the R 20 bend (same friction, more local wear).
- `check_bay.py`: the tubes now spread faster under the wrist, so they touched the transition flange's 36 × 36 opening
  (0.45 mm³ × 8) and, bending right above the plate, the straight pad holes (≤ 0.02 mm³). Fixed: the flange opening
  flares 2.6 mm wider in y at its underside (bolt wall 2.7 mm), and each pad hole is two chords along its tube.
  Now clean except the known light tube-to-tube touches (79 mm³ total, was 94).

## 2026-12-11: Wrist: real gear teeth; re-pack search says the layout is already tight

**Goal (owner):** the wrist's gears looked like plain discs ("no gears, just round circles"); fix them and make the
drive compact and working. Owner chose: keep the 17.07:1 two-stage spur train, cranks and rods; re-pack it.

**Setup:** `hardware/cad/wrist/` (`wrist.py`, `wrist_params.py`); the packing search was a one-off script over
`IDLER_PSI` / `SERVO_THETA` / `SERVO_ALPHA` per side (idler every 2°, servo every 3°, case every 15°) with the
`kinematics.train_gaps` rules plus the real sheath bundle points (`kinematics.bundle_points`).

**Result:**
- **Teeth:** all four gears per side are now involute spur gears (20°, full depth, tip m(z/2+1+x), root
  m(z/2−1.25+x), radial flank under the base circle, 0.05 mm backlash): 12 T m0.5 (+0.3 shift) on the horn,
  64 T m0.5 (−0.3) + 15 T m0.8 on the idler (bore 5), 48 T m0.8 on the crank (bore 16, 3 × M3 holes lined up with
  the crank at q = 0). Phased so a pinion tooth points into a gear space: both meshes 0.048 mm apart, no overlap,
  both sides. Full build: all solids valid, 15 poses clear (palm included), stops OK, `test_wrist.py` 13 passed.
  Printed parts unchanged.
- **Re-pack:** no gain. At the same frame bottom (−104 lowest part) the best layout is the current one (front
  −40.75 vs −40.6 now); 2 mm lower buys 1 mm at the front. Each side alone could go 4–8 mm further back, but then the
  two servo cases (they overlap in x, −4.3…4.3) collide. The size is set by the Ø 33 64 T stage-1 gear in front of
  the crank and by the crank sweep at the back (crank pin y up to 32), not by where the parts sit.

**Conclusion / next:** a smaller wrist head needs a different train, e.g. swap the stages (12:48 m0.5, then 15:64
m0.8 with the 64 T as a **sector** on the crank: same 17.07:1, the stage-1 gear shrinks from Ø 33 to Ø 25 and the
15 T pinion sees 25 % less load) but then the idler turns 443° over the range, so the absolute sensor would have
to move to the crank. Owner to decide.

## 2026-12-11: Forearm: spools held at both ends (tip bearings), deeper tube holders

**Goal (owner):** a holder at the tip of each spool (tensioner end), so the spool is held at both ends and is
stronger; longer holders for the PTFE tubes in the bay.

**Setup:** `hardware/cad/forearm/` (`params.py`, `parts.py`, `forearm.py`, `check_bay.py`, `print_spools.py`).
Owner chose the holders in the side covers (over a separate bearing plate or a plain pin).

**Result:**
- **Why:** each spool hung off the HLS output shaft as a cantilever. The extensor groove is 14.3 mm out, so at full
  stall (118 N) the shaft carried ~1.7 N·m of bending (~1.3 N·m at the 75 % torque cap). HLS has no side-load rating.
- **Tip bearing:** MR128ZZ (8 × 12 × 3.5) per spool, pressed into a Ø 16 boss on the inside of the side cover
  (pocket Ø 12.05, shoulder hole Ø 10.2). The tensioner's hat is now the journal: Ø 7.95 × 4.3, the centre
  screw's head sunk in it (Ø 4.4 recess, 1.77 mm wall), 0.5 mm gap hex → bearing. The bearings slide over the hats
  when the cover goes on, so the hats locate the cover; 6 × M2.5 (a middle pair added). The strands pull across the
  shaft, i.e. in the cover's plane, where it is stiff. Beam on two supports (servo bearing assumed 2 mm under
  the case top): the tip bearing takes ~74 % of the extensor's pull (87 N at stall) and ~43 % of the flexor's.
- **Cost:** spool top 21.0 → 22.2, section **77.9 × 77.2** (+2.4 mm wide; still under the wrist's 79.6). Side
  cover vents keep clear of the bosses: their exhaust drops 1746 → 1143 mm² (total exhaust still ~3800, the
  623 mm² intake stays the limit). Length unchanged.
- **Tube holders:** each PTFE tube now sits **6 mm** deep in its stop shelf (was 1.5); the two highest shelves meet
  the lane plate (2 mm). On top, every tube is guided 6 mm as well: lane plate (3) + a 3 mm pad per group of 4
  holes, snug Ø 2.1 (were 2.3 clearance), each hole tilted along its tube's fan path (≤ 0.026 mm off straight).
- `check_bay.py`: no new overlaps (bearings vs covers and hats are fits). Spool test set v3 with
  `tip_boss_test.stl`. Fusion design "Forearm" updated (not saved).

**Conclusion / next:** print the v3 test set: bearing press fit in the boss and hat slide fit (sand if tight). Check
in the real build that the covers go on without forcing the servo shafts (servo mounting tolerance vs bearing
positions); if they bind, open the cover screw holes so the hats can centre the cover.

## 2026-12-10: Forearm: newest spool (r 5), 2 mm aluminium turning rods, ventilation

**Goal (owner):** put the newest spool design into the forearm; let the strands slide over a 2 mm aluminium rod
where they turn up before the servo instead of the MR63ZZ idlers; ventilate the bay (air circulation now, a fan later).

**Setup:** `hardware/cad/forearm/` (`params.py`, `parts.py`, `layout.py`, `forearm.py`, `check_bay.py`,
`print_spools.py`), `software/tendra/tendon.py`. Owner chose spool r **5 mm** (was 6.5) when asked.

**Result:**
- **Spool:** groove r 5 (floor 4.8), ratchet unchanged (Ø 21, 30 teeth × 3 pawls, 4° = **0.35 mm** per click),
  hex 12 mm (2.0 tall), **hat** Ø 8 over the post top (0.7 grip, 0.8 roof), one M2.3 × 20 through hat + post into
  the shaft (19 mm = 4 mm in the shaft; verify), no washer; post Ø 4.6 with a Ø 2.5 screw hole; anchor tunnels Ø 0.8
  with 0.9 mm under the groove floor (chord 86°). Walls: tensioner groove → bore 2.3, anchor → bores ≥ 0.6, post 1.05.
  No hub/tensioner clash (pawl preload 1.4 mm³). Spool top 21.0 above the case (+0.4), section 75.5 × 77.2.
- **Loads (5 mm):** strand 118 N stall / 29 N rated; 0.4 mm line knotted SF 1.5 at stall → **cap the HLS torque at
  ~75 %** (`tendra.tendon`: 76 %). Fingertip force (index MCP, 90 mm) 7.4 N stall (was 5.7).
- **Rods:** 32 × 2 mm aluminium × 6 mm, one per lane, press fit through all three ladder walls (pushed in from
  outside), lane slot 2.4 mm. Rod load at stall √2 × 118 = 166 N → ~180 MPa bending (simply supported, 3.4 mm span;
  6061-T6 yield ~275). Friction factor e^(0.15·π/2) = 1.27 (μ estimated). The tighter turn made the bay **4.3 mm
  shorter**: 117 mm, wrist centre → bottom 277 mm (+10 with a fan). Lanes, fan and assignment unchanged (gap 1.84).
- **Ventilation:** chimney: intake grille in the 4 mm bottom plate (3 rings, **623 mm²**) under a 40 × 40 × 10 fan
  mount (32 mm pitch, M3 self-tapping pilots; spine screw counterbored; cable slot); ~5 mm plenum under the lowest
  servos; exhaust high only: side covers 1746, front walls 806, lane plate 446 → transition sides 1433 mm²; 155 mm
  chimney. Estimate: passive ~3 W at 15 K rise (inlet-limited); fan ~2 L/s → 30 W at ~12 K. Heat: idle 2–3 W,
  long hard grip 10–30 W.
- `check_bay.py`: no unexpected overlaps (rods only press into the frames; the fan sheaths' known light touches
  remain). Test print set `hardware/print/forearm/spool_test/` regenerated (v2). Tests pass.

**Conclusion / next:** passive airflow covers idle/normal use; fit the fan for long grips (switch it from the
ESP32 on HLS temperature readback). Measure: rod friction (weights over a 2 mm rod), servo temperatures in a long
grip with covers on, the M2.3 thread depth in the HLS shaft. If braid wears grooves into the aluminium, switch to
2 mm silver steel (same holes). Print the v2 spool test set and pick the pawl.

## 2026-12-10: Small ratchet spool for the 28BYJ-48 test motor

**Goal:** the forearm's ratchet tensioner spool on the test motor (shaft Ø 5, flats 3 mm, 4 mm deep, owner), smaller
overall, with a lower ratio (smaller spool radius = more pull per motor torque).

**Setup:** `hardware/cad/spool_ratchet_v0.py` → `hardware/print/v0/ratchet_spool/`. Same idea as the forearm spool
(hub with flexor groove + internal-tooth cup + post; tensioner with 3 staggered flexure pawls + extensor groove + hex),
but the hub has a double-D bore 4 mm deep and the tensioner is held by an M2 self-tapping screw + M3 washer on the post.

**Result:** spool r **4 mm** (forearm 6.5, old V0 10), Ø 14 × 12.1 mm (was Ø 21 × ~15), 8 mm hex, 24 teeth → 5° =
0.35 mm per click. All parts valid single solids; no hub/tensioner clash (only the intended pawl preload on the
tooth slopes, 0.77 mm³); walls: hub groove → bore 1.25 mm, tensioner groove → bore 1.6, roof over the shaft 0.5; the
hub anchor tunnel is turned to face a bore flat (~1 mm wall; it was ~0.2 mm facing the round side). Test plate: two
bore fits (+0.10 / +0.20) and three pawl arms (0.8 / 1.0 / 1.2).

**Conclusion / next:** owner prints and tests fit + clicks; feed the chosen fit and pawl into the script. With the
4 mm spool the joint moves 2.5× less per step than on the 10 mm spool: re-calibrate `K`.

**Iteration 2 (same day, owner):** spool r **5 mm** and the whole part 2 mm wider (Ø 16; teeth/cup +1 mm radius);
tendon tunnels deeper (middle 0.9 mm under the groove floor, chord 86°: the skin over the old tunnel would break;
walls to the bores 1.6 hub / 0.9 tensioner); motor hole a little tighter (fits +0.05 / +0.15, were +0.10 / +0.20);
the post's bottom 1 mm solid (1.5 mm of material over the shaft); screw pilot 1.6 → 1.8; a printed **cap** over the
top 1 mm of the post (Ø 7.4, fits inside the 8 mm hex socket, Ø 2.2 screw hole, rim 0.1 above the hex) replaces the
washer; the arrow moved onto the cap. Checks: all 6 parts valid single solids, no clash between hub, tensioner and
cap (pawl preload 0.66 mm³ only); M2 × 8 goes 6.8 mm into a 7.5 mm pilot.

**Iteration 3 (owner):** no separate cap: the **tensioner has a hat** on top of the hex (Ø 7.4, inside the 8 mm
socket) that goes over the top 1 mm of the post; its 1.2 mm roof rests on the post top and has the **same Ø 1.8
hole** as the post's pilot, so one M2 × 8 screws the tensioner to the hub (snug = locked, a little loose =
ratchet). Arrow on the hat. Total height 14.2. Valid, no clash. Watch: a self-tapping thread in both parts may
bind; then open the hat hole to 2 mm.

**Iteration 4 (owner):** hat 1.5 mm tall above the hex (was 2.2): 0.8 roof + 0.7 over the post, arrow 0.25 deep.
Screw now **M2 × 6** (5.2 mm into a 7.1 mm pilot; × 8 would bottom out). Total height 13.5. Valid, no clash.

## 2026-12-10: Tendon calculator: 0.15 vs 0.40 mm Dyneema on the HLS3606M

**Goal:** put numbers on the 2026-12-09 hand-pull findings (line strength, stretch, slack switching sides).

**Setup:** new `tendra.tendon` (`uv run python -m tendra.tendon`, tests `software/tests/test_tendon.py`). Index
`mcp_flex` (drum 7 mm), HLS3606M on the 6.5 mm spool, strand 0.40 m, 120° of PTFE bends at μ 0.1 (estimate),
finger 15 g at 45 mm. Line: EA estimated from break force / 4 % strain, knots keep 50 % (typical values, not measured).

**Result:**

| | 0.15 mm | 0.40 mm |
|---|---|---|
| knotted break / strand at stall (90 N) | 40 N → **SF 0.44** | 178 N → SF 1.97 |
| torque limit for SF 2 | 22 % of stall | 98 % |
| stretch at rated force (23 N) | 4.5 mm = 37° of joint | 1.0 mm = 8° |
| joint stiffness, both strands taut | 0.49 N·m/rad | 2.2 N·m/rad |
| gravity sag (taut) / drop when gravity flips, 1 click of slack | 0.8° / 6.8° | 0.17° / 4.4° |
| pretension per ratchet click (0.45 mm) | 1.1 N | 5.0 N |

Gravity needs only ≈ 0.5 N of pretension to keep both strands taut; 2 N gives a 4× margin.

**Conclusion / next:**
- Confirms the log's warning: **0.15 mm can snap at HLS stall**. On 0.15 mm, cap the servo torque at ~20 % of stall.
- The fall when gravity flips side is mostly **slack**, not stretch: even 0.45 mm of play gives a 4–7° drop. Any
  pretension above ~0.5 N removes it. Stretch under real grip loads is the bigger issue on thin line (37° at rated force).
- With 0.4 mm, one ratchet click adds ~5 N, i.e. **one click already reaches the 3–5 N target** (fine steps are
  softer in reality: sheath compression and bedding-in stretch are not modelled).
- Fingertip force at 90 mm: 1.4 N rated / 5.7 N stall per MCP. The force gap to the state of the art (45–80 N) comes
  from the spool/drum ratio and the servo, not the line.
- Measure the real line (hanging weights: stretch vs load over 0.4 m; a knot to failure) and replace the typical values.

## 2026-12-07: Forearm with 16 HLS3606M servos and ratchet spools; wrist on 2 × HLS

**Goal:** Model the full forearm: 16 HLS hand servos, an ORCA-style tightening spool on each, clean strands
that never touch, joined to the wrist and the palm. Owner's choices: all servos HLS (wrist too), spools face
out, spool radius 6.5, CadQuery first, then Fusion.

**Setup:** `hardware/cad/forearm/` (params, parts, layout, forearm, check_bay); the wrist rework was done by an
agent in `hardware/cad/wrist/`. The HLS3606M is modelled as one solid from the Feetech drawing (HLS3606M-C001,
2024-04-22); the STEP was not downloaded.

**Result:**
- Spool: hub on the horn (4 × M2 set-screw pins), ratchet cup with 30 teeth, tensioner with 3 staggered
  flexure pawls (4° = 0.45 mm of strand per click), 12 mm hex for a socket, M2.3 centre screw. Strand force
  90 N at stall, 23 N rated.
- Bay: two interleaved columns (left and right servos alternate every 12.5 mm), 74.7 × 77.2 × 122 mm. The
  single long column (first try) was ~215 mm long. Mirrored slots let the hub strand leave at the bottom, so
  one ratchet design fits all 16. Each strand turns 90° over an MR63ZZ idler into its sheath in its own lane.
- Sheath routing was the hard part. With lanes in columns and the 6 × 6 comb, every bend shape I tried (one
  shared fan, staggered heights, per-sheath arcs, a sorting plate) had crossings or too-tight bends. Best: one
  shared S-profile for all 32 (a ribbon) plus a full assignment search (8! × 2⁸ per column): no crossings;
  the closest pair passes at 1.84 mm in plan and 1.2 mm in 3D, so 15 pairs of 2 mm tubes touch lightly. The
  strands never touch. The fan is 80 mm tall (R ≥ 45, ≤ 52° per arc) to keep Bowden friction low.
- Wrist (agent): 2 × HLS + 17.07:1 two-stage spur train, absolute crank angle from an MT6701/AS5600 on the
  idler shaft (3.2 turns per crank range). Frame bottom raised to −110, 36 × 36 bundle opening, a free
  funnel below the comb. 13/13 tests, all poses clear. Needs a 50 % servo torque limit (gear stress).
- Forearm length from the wrist centre to the bottom plate: 282 mm (human ~260). No collisions in the bay
  except the intended ones.

**Conclusion / next:** Measure a real HLS3606M (horn seat height, tab holes, cable exit) before printing the
spine and frames. Print one spool set and test the ratchet. Open: servo cable routing, transition cover
fixing, the elbow end. Owner accepted the 75 × 77 section (a flatter 95 × 55 layout was not pursued).

---

## 2026-12-07: Sensing tips on the owner's finger and thumb tip shapes (preview)
**Goal:** owner modelled a human-like finger tip and thumb tip in Fusion (`hardware/cad/fingertip/ref/owner_{finger,thumb}_tip.stl`) and asked for the sensing tip inside those shapes: PCB + silicone, no moulds yet, "just let me see how it looks". Keep the joint part exactly as modelled.
**Setup:** `hardware/cad/fingertip/ref_tip/build_ref_tip.py` (meshes: trimesh + manifold3d, 1 mm inner offset from a winding-number SDF + marching cubes; ~1 min per tip). Joint part = the owner's model below z 5 (fingertip frame), untouched. Outer skin surface = the owner's surface. Stack numbers from `params.py`. Viewer: `ref_tip/out/ref_tip_viewer.html`.
**Result:** finger 13 × 16 mm, tip 28.5 mm past the DIP; thumb 15 × 16, 30.5 past the IP. Joint part unchanged on both (checked). Skin over every chip 5.45–5.55 mm, magnets 0.95–1.05 mm under the surface. No hard part enters the 1 mm shell (only the magnets, which sit in it by design), and no part overlaps another. Changes forced by the new shape: the pad board **tilts** to follow the curved pad (finger 13.7°, thumb 10.8°); the grid moved up 1 mm (chips at z 11 / 17, board z 9–19) because the block's underside is cut away to z 7.6 for the middle phalanx; the **finger pad board is 10.8 mm wide** (TT5 is 12) to keep 1 mm side skin on a 13 mm tip; **tip tab 4.6 mm** (was 6) with C5 moved beside the chip, else the tab reaches the nail; nail = U-shaped plate on the flat back, screws at z 13.8 / 18.6 (finger) to stay below the tab.
**Fusion build (same day, owner: "do it in Fusion"):** `hardware/cad/fusion_scripts/SensingTips/` copies the owner's two tip bodies out of Palm (read-only) into a new design and builds 26 named solids per tip from `fusion_layout.json`. Building real solids showed a problem the meshes hid: the tip chip sits almost level with the pad board's plane, so one 2 mm arc cannot join the two clamped board edges (finger needed 3.25 mm along the board, 2.4 available; no tip tilt 20–55° fixes it). Fix: an **S-shaped neck** (straight, small outward arc, main arc round a cylinder on the core corner). Thumb at 2.0 mm inner bend radius, finger at **1.5 mm** (~14× the flex thickness; OK for a one-time bend at assembly, below the 2.0 we had set as our own rule). Checked in Fusion: all bodies solid, joint volume identical, no overlaps except the nail screws in their pilots.
**Conclusion / next:** owner reviews the look. If kept: get STEP exports of the two tips, move the shape into the CadQuery build (moulds, checks), make a 10.8 mm TT5 variant + shorter tip tab in KiCad, and re-run the magnetics for the tilted board (gap unchanged, so it should hold). Open: the thumb's wire exit (its IP tendon uses the hub centre).

## 2026-12-07: Round fingertip (like a real finger)
**Goal:** owner: make the sensing fingertip round in cross-section instead of a rounded box.
**Setup:** `hardware/cad/fingertip/` with `SHAPE = "round"`. The outer solid is a prism of the constant cross-section (z 2…15.64) plus a loft over the tip, closed at the apex. Slow CadQuery stages (core, skin, mould base, moulds) are cached in `out/.cache/` (keyed by the params, the geometry and the function sources), so a stopped build resumes.
**Result:** 15 × 16.6 mm, tip 29.0 mm past the DIP. Every part one valid solid (core 1959 mm³, shell 912, soft 1221). Fixes on the way: `N_PAD` 3.5 (0.9 mm silicone over the magnet rims, was 0.75), `FLANGE_LIP` 1 mm (joins the skin flange to the shell), reg pins on the curved back. Lesson: OpenCascade booleans fail silently on coincident curved faces; reformulate (intersect with an offset, start a tool 0.5 mm inside) and guard each stage. Tests pass.
**Conclusion / next:** fix the cast-1 fill check (false fail, use volume accounting), re-run `check_fingertip.py`, decide the nail-screw heads (0.3 mm proud on the round back).

## 2026-12-07: Feetech sponsors the HLS3606M servos
**Goal:** owner: ask Feetech to sponsor the servos for the full hand.
**Result:** Feetech (sales068@feetechrc.com, cc aaron@feetechrc.com.cn) agreed on 2026-12-07 to sponsor 16–20 × HLS3606M plus one FE-URT2. Their request: a link to their product on the GitHub page. We offered in return: logo/link on the website and GitHub, mentions in videos and build logs, test data, and an open-source ESP32 HLS driver. Reply drafted asking for 20 pcs (16 + 4 spares).
**Conclusion / next:** send the reply with the delivery address; add the Feetech link to the README (dev → publish to main); budget for Norwegian import VAT on the shipment. Decide whether V1 goes all-HLS (one bus, one driver) instead of 6 HLS + 10 SCS0009; if so, update `CLAUDE.md`, `firmware/CLAUDE.md` and `config_v1.h`.

## 2026-12-06: Palm copy with the thumb seated in the palm
**Goal:** owner: make a copy of the palm with the seat from the same day's search (45° axis, centre in the palm). Leave the current palm as it is.
**Setup:** `hardware/cad/palm/build_seat.py` builds into `hardware/cad/palm/out_seat/`. Axis (0, −0.707, 0.707), centre (5, 10, 38), twist 30° about that axis. Thenar lip out to x = 19. Sweep cut kept out of the palm body. The two `cmc_rot` strands could not hold a PTFE bend (best try clashed by 1.1 mm), so they run in steel guides, R 5, departure 20°, idler wrap 120°.
**Result:** one chassis solid, 27.6 cm³ (the current palm is 26.4), valid, bbox x −74.5…19, y 7.1…39.7, z 3…68. The housing reaches 1.2 mm past the back face. Finger sheaths still bend at ≥ 15.1 mm; worst tube gap −0.41 mm (the accepted touch is −0.5). Thumb base part 3.7 cm³, one solid. Four specks (the largest is the 0.13 cm³ cover-boss sliver the current palm also has) were dropped from `palm_chassis.step`.
**Conclusion / next:** open `hardware/cad/palm/out_seat/palm_chassis.step` in Fusion. `params.py` is still the previous seat. If this copy is kept, move the seat into `params.py`.

## 2026-12-06: Where the thumb base should sit on the palm
**Goal:** owner: the thumb base is hard to place on the palm. Test seats, using the V1 fingers and the V2 thumb, and compare with the Fusion 45° pose.
**Setup:** `research/experiments/2026-12-06-thumb-base-seat/`. A seat is a rigid placement of the existing thumb (CMC centre, aim of the rotation axis, twist of the range). Screened ~290 seats, then refined the plausible ones against the real V1 finger positions: pad opposition, tip pinch, key pinch, thumb tip to the base of the little finger, and whether the 21 mm bearing housing sits in the palm, misses the wrist gap and stays clear of the index sheaths.
**Result:** the current centre (13.3, 3.2, 37.4) floats **10.8 mm in front of the palm face**, and the axis points partly out the thumb side, so the bearings never enter the palm. The shelf beside the index is only ~13 mm wide and the housing is 21 mm, so it cannot hide in the present outline. The Fusion 45° pose (axis straight out of the palm, centre 7 mm toward the index) still floats **7.5 mm in front of the face**. Moving that same axis to **(5, 10, 38)** puts the bearings in the palm (0.7 mm proud of the face, clear of the wrist, 6.6 mm from the index sheath line) with a 4 mm thenar lip. Every finger pad still meets within 2 mm. Key pinch goes from 1.0 mm to 4.9 mm. The little-finger base, which the current seat misses by 52 mm, comes within 6 mm. A 15° tilt back toward the thumb side recovers key pinch to 3.4 mm and gives up the little-finger base (18 mm short). Plot: `research/experiments/2026-12-06-thumb-base-seat/seats.png`.
**Conclusion / next:** keep the 45° axis aimed straight out of the palm. The missing move is back into the palm, not further sideways. Not put into `params.py` yet (the Fusion palm still has the owner's other edits). Next, if kept: one rigid seat in `params.py`, twist the zero ~12° so the pad pinches are off the −31° stop, grow the radial edge ~7 mm into a thenar lip, keep the sweep clip.

## 2026-12-06: Palm v2 (Fusion): thumb block tilted to 60° from the palm surface (owner's holes kept)

- The 30° no-tendon trial was wrong (owner meant 60° from the palm surface, 30° from straight out) and removed their tendon holes, so its three features were deleted.
- New method (owner: "just take the thumb base cube and tilt it and connect it"): the thumb block (code outline of the 45° housing) is cut out of the owner's current body **with everything inside it** (their holes and edits), rotated 15° about the world X axis through P (A1 → (0, -0.866, 0.5)) and joined back. The palm wall hole left behind is bridged by the block's swept positions (0–15°) inside the palm shell, minus the finger tube clearances and the thumb base's free space at 60°. Palm tendon holes outside the block are unchanged; the thumb guides (hand-bent) need re-bending to the moved exits.
- Fusion: `Thumb block tilted 60deg from palm (...)` + `Thumb 60deg: remove old block` + `Thumb 60deg: add tilted block`. One lump, 27.73 cm³.

## 2026-12-06: Palm v2 (Fusion): thumb base tilted to 30° from the palm (trial, no tendons)

- Owner: "60 degree from 90 degree, thumb 30 degree from ground": the cmc_rot axis is now 30° out of the palm plane toward the palm side, 0° sideways: A1 = (0, -0.5, 0.866), P unchanged at (6.26, 3.16, 37.42). Built in a scratch copy of the CadQuery palm with **no thumb tendon paths** (no guides, rot slots, idler pockets); only the housing, bearing bore, drum/fan cavity and the base sweep (clipped out of the palm; the swept base still never enters the palm body).
- Fusion: `Thumb base 30deg from palm, no tendons (from CadQuery)` + two combines on top of the owner's ~100 new edits (diff of the 45° and 30° code builds). One lump, 28.38 cm³; three 0.06 mm³ crumbs dropped.
- Not done: the straight-down rot guide holes (superseded by this trial), thumb tendon routing at 30°.

## 2026-12-06: Palm v2 (Fusion): swing hole closed, rotation strands leave straight back

- **Swing hole closed.** The 21 mm base sweep (`BASE_SWEEP_R`) cut an arc-shaped hole in the palm face at the 45° pose. A swept-volume check (the thumb base rotated through `ROT_RANGE` ±3° in 4° steps) shows the base never enters the palm body, so the sweep is now clipped to outside the palm envelope (scratch build only, env `SWEEP_CLIP`). Owner: "the thumb doesn't go there anyway".
- **Rotation strands straight back.** `ROT_DIR_BETA` 80 → 0 (they leave the drum toward the back), `ROT_WRAP_DEG` 60 → 135 (the idler turns them straight down to the wrist). Their sheath starts sit at y ≈ 26–27, z ≈ 30. PTFE (R ≥ 15) can't reach the clamp from there (20–34 mm sideways in a 25 mm drop), so the two rot strands now run in **steel guides (R 5)** like the other six thumb strands. Both route OK; no clash with finger sheaths; the four thumb-guide touches (≈ 0.6 mm, hand-bent) are unchanged. Cost: 135° wrap on the idler means more friction than 60°.
- **Fusion:** `Thumb rot strands straight back + swing hole closed (from CadQuery)` + two combines (diff of the old and new code builds, then the new tube clearances and thumb cuts). One lump, 27.18 cm³. A 54 mm³ piece of the owner's block inside the palm was left floating once the old idler housing moved, so it was dropped.
- **Next:** if kept, move the pose, `ROT_DIR_BETA`/`ROT_WRAP_DEG`, steel rot guides and the sweep clip into the repo code and re-check the thumb base part (crimp pockets depend on beta).

## 2026-12-06: Palm v2 (Fusion): thumb mount at 45° to the front, 0° sideways, 7 mm toward the index
**Goal:** owner: the thumb base on the palm 45° out from the palm toward the front, 0° left/right, then "clean everything up to look professional and bring it 7 mm to the left".
**Setup:** first a pure Fusion rotation (25° from the code axis, like the 10° step). It left open gaps and jagged leftovers of the old thenar wall, and a swept "bridge" gave a sawtooth, so both were dropped. Then the thumb was rebuilt from the CadQuery code with a scratch wrapper (repo files unchanged): one rigid move G (rotate about P so `a1` = (0, −0.707, 0.707), then −7 mm in X) applied to `THUMB_A1`, `THUMB_A2`, `THUMB_P`, `THUMB_EXITS_V2`, the V2 thumb's neck nodes (only for `palm_tools`) and its shapes. New P = (6.26, 3.16, 37.42).
**Result:** the `cmc_rot` sheaths could not be routed with the old idler layout (they left toward the back of the hand). A search over the departure angle and wrap found `ROT_DIR_BETA` 80° (was 20°) and `ROT_WRAP_DEG` 60° (was 95°): both sheaths route with R 22 / R 15 and 79° of turn. Finger sheaths unchanged (0 clashes); three pairs of the thumb's steel guides touch by 0.57–0.62 mm (code limit 0.5; the baseline had 0); the steel guides are hand-bent, so bend them apart a little. In Fusion: `palm_fusion − (old code − new code) + (new code − old code)`, the new code shape used as is in a box round the thumb area (x ≥ −10.2 in front of the palm face, x ≥ −5.4 behind it, plus the base under the thumb cells), then the new thumb voids and guide/sheath clearances cut. Your other Fusion edits stay (blocks at the ring/middle posts and inside the palm, removed bosses); the old `Thumb strand channels` went with the old housing. One solid, 27.43 → 26.35 cm³. Timeline: `Thumb 45deg front + 7mm left tools (from CadQuery)`, `Thumb 45deg: remove old thumb area`, `Thumb 45deg: add new thumb housing` (replacing the three 10° steps).
**Conclusion / next:** the result in the thumb area is the code's design, so it is clean, but the base sweep (r 21) now leaves an arc-shaped opening in the palm face above the housing. Possible next step: close it with a wall round the sweep. If the owner keeps this pose, put it into `params.py` properly (axes, P, exits, idler angles) and re-check the thumb sweep, opposition and the thumb base part (its crimp pockets depend on `ROT_DIR_BETA`); the sim still uses the old axis. Lesson: rotating a housing by more than ~10° inside a finished Fusion body doesn't work cleanly; regenerate from code and transplant only the difference.

## 2026-12-05: Palm v2 (Fusion): thumb housing tilted 10° for a better grip
**Goal:** owner: a new version of the palm chassis only, with the thumb mount turned further out and in front of the palm for a better grip, keeping all Fusion edits so far.
**Setup:** Fusion document "Palm v2" = copy of "Palm" (version 6, saved first). Earlier the same day in "Palm": the two Ø2.1 holes were joined into one bore ("Connect holes"), and the two Ø1.2 `cmc_rot` strand holes got a straight 2 mm open-top channel over the hole ("Thumb strand channels").
**Result:** the `cmc_rot` axis was tilted 10° toward +X and −Y about the CMC centre P (13.26, 3.16, 37.42): (0.410, −0.565, 0.716) → (0.505, −0.633, 0.587). Method: housing, free spaces, shell and finger sheath clearances exported from the CadQuery code, then in Fusion: cut the housing region out, rotate it (with all the Fusion edits in it), join it back, fill the old wall gaps (176 mm³), and clear only the new drum and sweep space above the housing (r 21.5). Three timeline steps: `Thumb rotate 10deg tools`, `Thumb rotate: cut old housing`, `Thumb rotate: join new housing`. Checks: one solid, bearing bore on the new axis (0°), the index `mcp_flex` sheaths needed 20 mm³ of clearance grooves in the housing (≥ 4.3 mm wall left to the bearing bore), finger sheath overlap unchanged (2.67 mm³), 27.43 → 27.27 cm³. Lesson: the Fusion palm already differs from the code around the thumb (~300 mm³ of material where the code has free space), so the code's free spaces were not re-cut into the rotated housing.
**Conclusion / next:** the thumb base part, the V2 thumb, its 8 strand guides and the 2 `cmc_rot` sheaths still follow the old axis; re-route them (and check the thumb sweep and opposition) before printing. The joins between the old thenar facet and the new housing top show small steps. The code (`THUMB_A1` in `params.py`) and the sim still use the old axis.

## 2026-12-05: Sensing fingertip CAD (5 taxels, skin cap, nail, moulds)
**Goal:** owner: build the sensing component that mounts on the Tendra Finger tip (space for silicone, PCB, magnets), plus a taxel on the tip top. Agent team: CAD (Opus), magnetics sim (Sonnet), electronics spec (Sonnet).
**Result:** reference = the *visible* fingertip of Fusion "Tendra Finger" (13 × 16 mm, top 25.5 mm past the DIP; the −Y body measured earlier was a hidden old copy), exported to `hardware/cad/fingertip/ref/`. CadQuery model `hardware/cad/fingertip/`: printed core (z < 5 unchanged except the +x tendon slot filled near the axis), flex PCB (0.11 + 0.2 FR4 stiffener) with 2 × 2 MLX90393-011 on the pad (0x0C–0x0F) + MLX90393-012 tip chip (0x10) on a 30° facet, N52 Ø2 × 1 magnets 3.5 mm above the chips in a checkerboard, skin = 1 mm Dragon Skin 20 shell holding the magnets + Dragon Skin 10 soft layer, printed nail clamping the skin flange (2 × M2), brass M1.6 board screw, 4 wires through a hollow brass DIP pin on +x (length change 0.000 mm vs 10.1 mm for a back exit), two-step casting moulds. Finished tip 15 × 18.5 mm, top 28.7 mm past the DIP. `check_fingertip.py`: 0 failed (no overlaps, DIP 0–90° clear, skin ≥ 1.0 mm); `pytest hardware/cad/tests` 87 passed. Magnetics (`research/experiments/2026-12-05-fingertip-sensor/magnetics/`): 8 mT rest, 9 mT/mm press, 3.3 mT/mm shear, MLX90393 GAIN_SEL 0; checkerboard cuts far field 4× and steel false signal to ~14 % of 1 N; Ecoflex 00-30 too soft (saturates ~1.8 N). Electronics (`.../electronics/PCB_SPEC.md`): one bus per finger, ~350–490 Hz per finger, TCA9548A hub first; MLX90393 stock at LCSC is thin.
**Conclusion / next:** owner (2026-12-06): larger tip OK; fingers use the DIP linkage (default build), thumb keeps its IP tendon (later variant). Focus on the 4 fingers. Fusion (2026-12-06): copy "Tendra Finger - sensing tip" made; in it a separate component "Middle phalanx (sensing)" (copy of Body30 + Ø4.1 hole through the 1 mm +x cheek, 13.2 mm³ removed) and "Sensing fingertip (CadQuery)" imported at the DIP (original middle/distal bodies hidden there, original design untouched, not saved); Fusion interference check of the 26 bodies: 0. Next: bench: print core + moulds, cast skins, single-taxel force test (Dragon Skin 10, 3.5 mm gap).

## 2026-12-05: Fingertip touch sensor build plan (2 × 2 per finger)
**Goal:** owner: 2 × 2 magnets over 4 three-axis sensors in each fingertip, using the Fusion "Tendra Finger" tip as reference. Plan the assembly, PCB and steps.
**Result:** `research/experiments/2026-12-05-fingertip-sensor/PLAN.md`. Measured the Tendra Finger distal read-only: tip block ~14.5 × 14.5 mm, ~16 mm long past the DIP knuckle, flat pad ~13 × 11 mm (V1 export tip is 11 × 15 mm, thumb 19.4 × 19.5). Plan: 12 × 12 × 0.6 mm board "TT-4" with 4 × MLX90393 at 6 mm pitch (0x0C–0x0F), checkerboard N52 magnets (Ø2 × 1 at ~3.5 mm or Ø3 × 1 at ~4 mm gap, so the field stays under ~45 mT at full compression, on-axis estimate), two-layer silicone cap with a lip lock, 4 wires across the joint axes, TCA9548A hub first.
**Conclusion / next:** owner to confirm the reference tip and pad side; then order bench parts and run a single-taxel test (magnet size, gap, silicone) while the PCB is designed in KiCad.

## 2026-12-04: Fingertip touch idea: 4 magnets + 4 three-axis sensors under silicone
**Goal:** owner: touch in every fingertip for pressure and slip, using four 3D magnetic sensors and four magnets per tip under silicone. Research the idea before developing it.
**Result:** `research/references/hands/magnetic-fingertip.md`. The same family as uSkin, ReSkin/AnySkin and NYU's eFlesh (2025, open source: discrete N52 magnets in printed TPU, normal-force RMSE 0.27 N, shear RMSE 0.12 N, slip 95 % on unseen objects at 100 Hz). Main risks: steel objects and the hand's own magnets (fix: alternating magnet polarity, a reference chip, interference tests), silicone axis crosstalk (fix: nonlinear calibration), drift (fix: re-zero when free), 20 chips on the bus (MLX90393 has 4 addresses, so one mux channel per finger).
**Conclusion / next:** the idea is sound. Next is a bench test of one fingertip-sized block with 4 × MLX90393 and 4 alternating magnets, comparing cast silicone with an eFlesh-style TPU print. Measure force range, rate and steel/pinch interference before the V1 fingertip CAD.

## 2026-12-04: Slimmer palm and thumb base, stepped sheath sockets, reachable wrist screws
**Goal:** owner: palm and thumb slimmer, better looking and working; trim the side that sticks out; join the knuckle posts; sheath sockets as a Ø2 bore + Ø1.1 hole with a clean stop; easy to mount on the wrist.
**Result:** `hardware/cad/palm/`:
- Sockets: one stepped hole per sheath (Ø2.0 × 6, chamfered mouth, 1.5 mm shoulder, Ø1.1 strand hole). The shoulder is the lower half of the knuckle plate. First try (shoulder under the plate, 2.9 pitch) broke the little finger's R ≥ 15 ribbon (13.7 mm), and per-tube fallback paths clashed. Moving the stop into the plate gave back 2.5 mm, and pitch 2.8 × 2.6 keeps the ribbons parallel: 0 clashes, R_min 15.0.
- Knuckle posts joined by a flat bar in each gap; little side trimmed from x −79 to −74.5; back 1.5 mm thinner; flat thenar facet instead of the thin slivers round the thumb.
- Thumb base: 6701 → 6700ZZ, drum flange r 8.6 → 8, housing + idler tail as one prism (octagon 21 across flats), U623 → MR63ZZ idlers. A scan of strand direction / wrap picked 20° / 95° (all routes valid, 4.3 mm to the idlers). Checks: free range 0 mm³, stops 2° past both limits, thumb sweep 0 mm³ (20 poses).
- Chassis 31.5 → 26.4 cm³ (41 → 34 g), base part 4.1 → 3.7 cm³.
- Wrist mount: the flange is solid only on its two lug tops, so screws from below are impossible. The 4 × M3 moved onto the lug tops (±19, −7.5/+7); a search found key directions (10–24° tilt) so every screw is driven from the open back with a 2.5 ball-end key; tested.
**Conclusion / next:** print one knuckle post to tune the bore fit and check the stop; the thumb yoke width (26.5) is set by the V2 metacarpal hub, so port and slim the thumb itself next; MR63 strand radius 3.25 is 6.5 × the strand, watch wear.

## 2026-12-03: Wrist with 2 servos and push rods
**Goal:** owner: "make the full wrist and how you think it shall work … work in the real world"; chose 2 servos + push rods, scope wrist + drive + forearm top.
**Result:** `hardware/cad/wrist/`: hollow cardan (dev outer on ±Y, flex inner), 4 mm pins in 624ZZ, 2 × STS3215 → 20/50 T gear (2.5:1) → crank on MR105 → rod with rod ends → swivel gimbal on the palm flange. Flexion 1.38 N·m continuous / 4.13 peak, deviation 3.88 / 11.6; transmission angle ≥ 34.1°, no toggle; free sheath bundle R ≥ 16.8. All parts valid, 15 poses (flex × dev) collision-free incl. the palm chassis (sanity 253 mm³), stops hit 2° past each limit. Forearm top 79.6 × 87.4 mm, frame bottom z −125.5. Lesson: the free sheath bundle sweeps ±19 mm near the joint, so nothing of the forearm may stand above z −32 inside it.
**Conclusion / next:** pinion stress 239 MPa at stall (brass limit ~250): limit servo torque to 70 % or use a steel pinion; check the rod end's 13° on a real part; print and test the bearing fits; design the lower forearm.

## 2026-12-03: Thumb base built into the palm, rotation strands from the back
**Goal:** owner: thumb base "way cleaner", `cmc_rot` tendons in from the back side, only the base shown (no thumb).
**Result:** the separate mount is gone: 2 × 6701ZZ press into a bore in an octagon thenar housing that is part of the palm; stop posts on the palm; one printed spinning base (sleeve, drum, yoke), no cap or screws. The two `cmc_rot` strands leave the drum on the back side, roll over a U623ZZ idler each (inside the housing's tail, 105°) and continue as PTFE sheaths (R ≥ 15, 0 clashes, ≥ 0.8 mm from every finger sheath). Checks (`check_thumb_base.py`, each proven by a forced overlap): no contact over −31…110°, stops 2° past each limit, idlers clear of the lug, the V2 thumb above the base clear of the palm in 20 poses. Chassis 32 cm³.
**Conclusion / next:** print a bearing test ring to tune `BEAR_FIT`; port the V2 thumb (above the base) into the repo; finish the wrist (`hardware/cad/wrist/`, interrupted by a usage limit).

## 2026-12-03: Compact thumb base (mount + rotating base)
**Goal:** owner: make the thumb base "way smaller and cleaner", fewer separate parts; only the base (mount + rotating base).
**Setup:** edited `cloud-claude/2026-11-09-v2-hand-cad/cad/thumb.py` in place (git keeps the original); palm interface numbers in `hardware/cad/palm/params.py`.
**Result:** 2 × 6704ZZ (20 × 27) → 2 × 6701ZZ (12 × 18): housing Ø31 → Ø23, flange Ø42 → Ø35 (bolts R 18.5 → 14.5), rot-strand socket block moved in under the cheek sweep (w 15.3–23.5 → 10.5–16.5), stop posts as small sectors instead of a full collar. Cap + 3 × M2 screws removed: the lower inner race is pressed on the sleeve and the PTFE neck eyelet (now Ø4) is pressed into the sleeve end. Base parts 21.7 → 13.9 cm³, max radius 25.5 → 19.0 mm. Checks: hard stops 2–4° past every limit (unchanged), 0 of 28 poses collide, strand routing and coupling identical, palm: 0 interference over the thumb sweep, PTFE routes 0 clashes; `cmc_rot` strand wrap 236 → 219°.
**Conclusion / next:** press-fit inner race means the base comes apart only by pressing; if that's a problem, add a 12 mm circlip groove. Then port the thumb into `hardware/cad/thumb/`.

## 2026-12-03: New palm in CadQuery: sheaths stop right under each finger
**Goal:** owner's brief: a new palm for the V1 fingers. Tendons run in sheaths from the forearm through the wrist into the palm and stop right under each finger (the knuckle plate's square holes), 1X-like, with a 1X-like thumb from the V2 study, correct sizes, non-organic so it is easy to customise. Owner chose: wrist centre → middle MCP **95 mm**, frame + dorsal cover, palm-side wrist interface only, **CadQuery**.
**Setup:** `hardware/cad/palm/` (`params.py` = every size, `routing.py` = sheath paths + checks, `palm.py` = CAD → STEP/STL). Finger seats measured from the owner's `hardware/cad/palm.f3d`; thumb and wrist from `cloud-claude/2026-11-09-v2-hand-cad/` (thumb placed by a pure shift anchored on the middle MCP).
**Result:** chassis 27 cm³ (~35 g PETG; V1's solid palm was 149 cm³) + 4 cm³ cover. Per finger one 2 × 3 socket pocket (2.6 pitch, 1 mm stop shoulder, Ø1.2 strand holes); each finger's six PTFE 1 × 2 sheaths are a ribbon of parallel offset arc–line–arc curves (R ∓ δ) into a 6 × 6 bundle at the wrist; thumb strands in bent 18G steel guides, `cmc_rot` over 2 MR63 idlers in a thenar block. Checks: PTFE R ≥ 15.1 mm, 0 tube clashes (6 pairs touch ≤ 0.43 mm, accepted), thumb sweep (20 poses) and V2 wrist ±50° flex × −30…+20° dev (15 poses) interference-free (each test proven by a forced overlap), V2 thumb still opposes every V1 finger (pads 0.4–2.0 mm, tip pinch 0). 7 tests in `hardware/cad/tests/test_palm_routing.py`; full suite 377 passed.
**Conclusion / next:** port the thumb out of the study into `hardware/cad/thumb/`, then the wrist (cardan + sheath clamp) and forearm servo bay for the 16-servo layout. Bench-test friction of the thumb guides (122–157°, `cmc_rot` up to 236° incl. idler) and PTFE creep under load before printing the full palm.

## 2026-12-03: Buy HLS3606M servos for a test
**Goal:** owner decision: buy Feetech HLS3606M servos to close the fingertip-force gap (~3.4 N now vs 45–80 N in leading hands).
**Setup:** plan from `research/references/hands/README.md` (open question 1) and `research/references/hands/actuators-and-control.md`. HLS3606M: 0.59 N·m at 6 V (2.6× the SCS0009), 1:205 coreless, 12-bit magnetic sensor, current feedback + constant-current (force) mode, 20.6 g, 23 × 12 × 27.5 mm, ~US$30.
**Result:** buy **1–2 first**, not 6. Test one on the V0 index MCP rig (`index_mcp_flex`) before committing to the 6 high-load V1 joints (4 × `mcp_flex`, `thumb_cmc_flex`, `thumb_cmc_rot` = servo IDs 2, 6, 7, 9, 12, 15).
**Conclusion / next:** before it can run: new spools for its 25T / 4.95 mm spline (SCS0009: 20T / 3.95 mm), an `HlsServo` `MotorDriver` (HLS memory table, goal current reg 44 at 6.5 mA/unit, protection current reg 28), and preferably its own bus (Feetech advises against mixing HLS and SCS). Check the mounting-ear hole positions and that 0.4 mm line and printed drums survive ~80 N of tendon force. Measure the tendon force the index really needs, then decide on the other 4–5.

## 2026-12-02: Better Claude Code setup (split CLAUDE.md, hooks)
**Goal:** owner: research how Claude Code works best and what people add to it, then apply it here.
**Setup:** web research on common practice (short root CLAUDE.md, hooks for hard rules, skills for repeated workflows, subagents with a fixed model, permission allowlists).
**Result:** the root `CLAUDE.md` went from ~200 dense lines to the project-wide essentials; the details moved word for word into `hardware/`, `firmware/`, `sim/` (+ `software/`, which imports it) and `website/CLAUDE.md`, which Claude Code loads only when working in that folder. Hooks in `.claude/settings.json` → `.claude/hooks/guard.mjs` (Node): block edits to the raw Fusion export, block commits/merges on `main`, `ruff format` only the edited lines of Python files (40 files aren't fully formatted, so whole-file formatting would add noise), and remind Claude to regenerate models after converter/export edits and of the safety rules after firmware edits. All tested with simulated tool calls.
Then (same day) project skills for the repeated workflows: `/media-inbox`, `/regen-models`, `/log-entry`, `/publish-main` (owner-only), and a `firmware-safety-reviewer` agent on Opus (boot safety, pins, power, limits, builds both envs).
**Conclusion / next:** `/fewer-permission-prompts` for a safe allowlist (owner's call, it changes permissions).

## 2026-12-02: Clean public main, everything on dev
**Goal:** owner: the public repo had too much research and work-in-progress; keep a cleaner `main` and one branch with everything.
**Result:** `dev` = everything (the working branch). `main` = dev minus `research/`, `cloud-claude/` (the cloud agent studies), `scripts/`, the internal website notes (`PLAN`, `FILL-IN`, `SEO`, `DEPLOY`), the Colab benchmark scripts, the disabled `grasp_teleop.py` stub and the media inbox tooling. `scripts/publish-main.sh` copies dev onto main as one commit. A public summary of the key decisions and lessons is in `docs/research.md`; links to the research now point at the `dev` branch on GitHub. Git history on main still contains the old files (nothing is hidden, only tidied).
**Conclusion / next:** work on `dev`, publish to main when something is ready.

## 2026-11-12: V2 concept hand in code CAD (agent team)
**Goal:** model a complete hand with thumb, 2-DOF wrist and forearm, with one common drum radius ("same distance on each degree"), DIP coupled to PIP, PTFE tubes through the wrist and the best thumb possible.
**Setup:** 5-agent team (tools, finger, thumb, wrist/forearm, integrator) and an adversarial reviewer; CadQuery 2.8, renders via three.js in headless Chromium. Everything is in `cloud-claude/2026-11-09-v2-hand-cad/`.
**Result:** 7 mm drums on all 16 servo joints (0.1222 mm/°, ratio 1.4); coupling ≤ 0.19 mm; DIP bar within 0.5°; new roll-pitch thumb reaches every fingertip; 7 poses (fist, power grasp 55 mm, pinches, wrist ±50°) with no interference; hand 170 g, 751 g with forearm. Review: plain PTFE 1 × 2 tubes yield and shorten ~8 mm at SCS0009 stall (≈ 70° of joint), friction leaves 45–75 % (fingertip ≈ 2–2.5 N), wrist gear 3–5× undersized, eyelet radius 0.43 mm will fray the line.
**Conclusion / next:** keep the geometry; switch to a compressionless housing (PEEK tube or lined steel coil) with ferrule end stops and a Ø3 roller at the knuckle; bench-test one tube and one finger before printing. Owner decisions listed in the study README.

## 2026-11-04: V1 wrist study (bend + wave, all tendons through)
**Goal:** what a 2-DOF wrist needs so all 32 servo strands (16 loops) cross it cleanly and strongly.
**Setup:** 4-agent research team; reports, maths script and summary in `cloud-claude/2026-11-04-v1-wrist/`.
**Result:** bare strands are hopeless (up to 25° finger motion from wave); PTFE sheaths with both ends clamped remove the coupling. Bundle ≈ 13–15 mm → hollow oval cardan with a ≈ 22 × 14 mm opening, wrist gap ≥ 30 mm (tube bend radius 24 mm), tube slack up to ~7 mm. Torque target ≈ 1.3 N·m continuous / 2.5 peak (hand 0.20 N·m alone); SCS0009/SCS2332 too weak, 2 × STS3215 + 2:1 belt suggested. Friction at full bend leaves 73–88 % of the force (43–71 % for the worst thumb strand).
**Conclusion / next:** owner decisions (motors, controller/protocol, ranges, error budget), then router bundle routing + a printed test wrist before the sim and Fusion rebuild.

## 2026-10-19: Journey page rebuilt as a big-picture story

**Goal:** The owner found `/journey` too messy (44 events on a 5-lane subway map plus day-by-day chapters) and did not want to say what was done every day. Show instead what has been built overall and where we are on the roadmap, about the hand only.

**Setup:** `website/content/journey.json` rewritten (`now`, `chapters`, `lessons`, `next`; `tracks`/`days`/`events` removed); new `JourneyProgress`, `JourneyChapters`, `JourneyLessons`; `JourneyMap/Days/Dropped` deleted. Two new MuJoCo renders in `media/screenshots/` (V1 hand, scripted grasp of a cylinder), made with an offscreen `mujoco.Renderer` (light skybox, tendons and sites hidden).

**Result:** Hero (the goal) → the 5 roadmap milestones with "We are here" on step 1 and its sub-steps (prototype built ✓, full hand designed ✓, learning to grasp in sim = now, build V1 and real grasping = next) → 4 chapters (first hand, full hand designed, digital twin, learning to grasp) → 4 lessons (fewer motors, position feedback, stiff fingertip link, reward hacking) → what's next. Website, design and logo work left out. Typecheck, lint and production build pass.

**Conclusion / next:** Update the journey only when a milestone step changes or a big chapter is reached, not with every log entry (rule changed in `CLAUDE.md`). Replace the sim renders with photos of the built V1 when it exists.

## 2026-10-17: The Tendra logo
**Goal:** a logo for the website, Google results and social links that joins the vision (a robot that does what people do, hand first) with the project.
**Setup:** four rounds of concepts on a comparison page (light, dark, app tile, wordmark, mock Google result, real 48/32/16 px sizes); marks drawn on a 64 × 64 grid, rendered with resvg.
**Result:**
- Round 1: open jointed hand, finger + thumb around a ball, a "T" whose stem is a curling finger. The owner liked the open hand best.
- Round 2 (open hand variants): fanned fingers reaching for a dot looked like the middle finger being shown; all three phalanges per finger was too busy.
- Round 3 (vision-first, no joints): sunrise hand, cupped hands with a ball, hand in an orbit. None liked. A smooth hand with a circle in the palm was dropped before showing: it looks like a hamsa.
- Round 4 (six versions of the first hand): **C2 "Wave" chosen**: four fingers with a knuckle gap each and the thumb swung out, tilted 14° forward, as if it is moving.
- Built into the site: `website/scripts/make-brand.py` (single source of the geometry) writes `public/brand/` (mark in dark/blue/white SVG, app icon SVG + 512 px PNG) and the Next.js icons `src/app/icon.svg`, `apple-icon.png`, `favicon.ico` (16/32/48). Nav mark = white hand on the blue tile (CSS data URI). JSON-LD `Organization.logo` → the 512 px PNG (Google wants raster ≥ 112 px). The share image shows the logo top-left and large on the right.
**Conclusion / next:** simple beats clever at 16 px: keep a shape people recognise and change one thing. Still open: X/Instagram profile pictures (use `tendra-icon-512.png`), and a wordmark file if print or slides need one.

---

## 2026-10-06: Calm control built (Steps 0–3), and a GPU reset bug found
**Goal:** implement the plan in `research/ai/smooth-control.md` so the next training run is calm.
**Setup:** agent team (arm damping, CAPS loss, motion layer, deploy-time calm filter) + an independent review; CPU eval on the old CPU policy `runs/arm_right`.
**Result:**
- Eval (`sim/eval_grasp.py`) now reports shaking directly: `wshake` / `fshake` = back-and-forth motion per step while holding (second difference), plus jerk, CAPS `fft` score and a 95 % interval on success. Eval and video run a policy in the conditions it trained in (`trained_settings`).
- Baseline (old policy, damped arm): wrist moves 2.3–3.2 mm per step while holding, 1.0–1.5 mm of it shaking; the fingers' back-and-forth is larger than their net motion (nearly all shaking).
- Both envs: smaller filtered wrist commands, harder finger filtering, `action_rate` 0.5 (wrist × 4) + `jerk` 0.2 outside the curriculum, a `still` reward, observation-noise floor, targets ramped over the 4 ms physics steps (finger peak acceleration −47 %). Old saved configs load with legacy values.
- Arm servos damped (`ARM_KV_SCALE` 4): wrist-step overshoot 29–48 % → 0–1 %, settling 0.11–0.15 s.
- CAPS (temporal + spatial smoothness loss) hooked into Brax PPO, on by default.
- **Bug (old):** on the GPU an episode end reset only the physics, not the env's per-episode memory. The policy's time input grew without bound, and the +30 success bonus fired only once per world per training chunk. Fixed (`new_episode`); the 18 M policy trained with it.
- A deploy-time calm filter (deadband, rate limit, hold latch) neither hurts nor calms the old policy once its wrist bug was fixed: filtering a shaky policy's commands does not fix it. Kept for the firmware.
- Mirror test: a finger 0.3–0.5 mm from the cylinder touches on one side and not the other with the damped arm; the test now ignores touch flags within 0.5 mm.
**Conclusion / next:** train run `calm1` on Colab with the new kit (`runs/colab/tendra_gpu_kit_c9b3d006.zip`, notebook `train_grasp_gpu.ipynb`), then compare `wshake` / `fshake` with the baseline.

---

## 2026-10-06: Why the grasp policy shakes, and a plan for calm, reliable control
**Goal:** the 18 M-step Colab policy lifts objects but shakes, even when it should be still. Find out why, and how the best robots get smooth, steady and reliable.
**Setup:** agent team: three web researchers (smooth RL, state of the art, the control layer) and a read-only code diagnosis with experiments on the CPU `GraspEnv` (nominal model, right hand, cylinder). The trained policy itself is on Drive, not on the laptop, so it was not measured yet.
**Result:**
- The physics is calm: zero action and a constant holding action are still (< 0.01 mm per step). The shaking comes from the policy's step-to-step changes, amplified by the setup.
- Wrist actions are big (one full action = 14.4 mm / 5.5° per 50 ms step) on an under-damped arm (38 % overshoot, rings at 4.8 Hz); a "correct the full error" controller goes into a 2 cm, 4.8 Hz wobble.
- The reward pays almost nothing for calm: action rate 0.1 × `penalty_scale` 0.3 makes visible jitter cost ~1e-4 per step against ~9 per step for holding; no reward for being still; nothing to aim for after success.
- The viewers add noise training never had: `rollout_video.py` uses `dr_level` 1.0 and `eval_grasp.py` always adds 3 mm observation noise, while training was still at `dr_level` 0.
- Research: leading systems stack layers (slow "brain", fast chunked policy, a motion layer with interpolation and a hold latch, gentle servos) and measure reliability with regression suites and confidence intervals. DPPO reports a plain PPO policy at 88 % in sim that failed on the real robot from jitter.
**Conclusion / next:** plan in `research/ai/smooth-control.md`; notes and scripts in `research/experiments/2026-10-06-smooth-control/`. Next: download `policy_best.npz`, run `jitter_probe.py`, add calm metrics to the eval, then retrain "calm v2" (smaller, filtered wrist actions, damped arm, stronger action-rate + jerk penalties, a hold-still reward, observation noise from the start, CAPS).

---

## 2026-10-05: Website ready for a Vercel deploy
**Goal:** make the website safe, fast, reliable and findable (search engines and LLMs) before the first public deploy, and remove visible placeholders.
**Setup:** agent team (content, security/Vercel, perf, seo, a11y, code review), then a local production build checked with curl and Chrome.
**Result:**
- Placeholders and visible TODOs removed (6 gallery items, 14 placeholder SVGs, BOM/print-setting TODO cells); what to fill in later is in `website/FILL-IN.md`.
- Security headers + a static CSP (no nonces, pages stay static); `'wasm-unsafe-eval'` is needed because drei's GLTF loader starts the meshopt WebAssembly decoder (the browser check caught it: the 3D hand was blocked). No source maps, `X-Powered-By` off, `npm audit`: 0.
- Site URL from env (`NEXT_PUBLIC_SITE_URL` → Vercel production URL); `vercel.json` skips builds when `website/` and `media/` are unchanged; error pages; steps in `website/DEPLOY.md`.
- SEO/GEO: per-page canonical + OG, JSON-LD (Organization, WebSite, SoftwareSourceCode, TechArticle, FAQPage, ImageGallery), `/llms.txt` + `/llms-full.txt`, AI crawlers allowed in robots.txt; off-site steps in `website/SEO.md`.
- Privacy: `media/screenshots/...-with-people.png` (faces) is now `"public": false` in the catalog and no longer copied to the site. It is still in the public GitHub repo's history (owner to decide).
- Lighthouse: accessibility 100, desktop performance 93–100. Mobile performance unmeasured (laptop too loaded; re-run with PageSpeed Insights after deploy).
**Conclusion / next:** owner imports the repo on Vercel (Root Directory `website`), then Search Console + Bing Webmaster Tools once a domain exists.

## 2026-10-04: First two-arm run on a Colab T4 (gpu3)
**Goal:** run the 2026-10-03 kit on free Colab and measure speed and learning.
**Setup:** Colab free tier, Tesla T4 (15 GB; JAX sees 10.9 GB), notebook `train_grasp_gpu.ipynb`, run `gpu3`, 1,024 envs (eval 256).
**Result:**
- Fixes needed on Colab (all in `make_train_notebook.py` / `train_brax.py` / `grasp_env_jax.py`; the local kit `tendra_gpu_kit_f63ef07f.zip` has them, the one on Drive does not):
  - Colab ships jax 0.11 with a CUDA 13 plugin, which clashes with jax 0.9.2 ("PJRT_Api already exists"). The notebook now uninstalls `jax-cuda13-plugin` and `jax-cuda13-pjrt`.
  - Warp ran out of memory at 2,048, 1,024 and even 512 envs. Its mesh-collision (CCD) scratch arrays are sized by `naccdmax`, which defaults to `naconmax`. Fix: per world 64 contacts, 40 CCD contacts and 300 constraints; JAX preallocation off; eval 256 envs; T4 1,024 envs.
  - Stopping a Colab cell sends Ctrl-C to the whole process group, so it killed the background trainer. The trainer now starts with `start_new_session=True`.
  - The smoke cell takes ~15 min (each curriculum chunk recompiles), not 1–3.
- Timing: first eval after 3.5 min, the training step compiled in ~13 min, and the first training eval came at 2.29 M steps after 18.4 min. Return was 19.4 → 57.8; success 0, lift 0.02 cm (expected this early). No blow-ups.
- Colab disconnected the runtime ~2 min later, at ~22 min of training. It would not reconnect, probably because the free tier's daily GPU quota was used up after a day of setup runs. `params_latest.pkl` at 2.29 M steps is on Drive, and running the same command resumes from it.
**Conclusion / next:** the pipeline works on a GPU. Free Colab is too short for long runs, since each start pays ~15 min of install and compile. Next: upload the f63ef07f kit and the new notebook, and resume when the quota resets (or use Colab Pro / an L4). Measure steady-state steps/s from `progress.csv`. Possibly raise Warp's EPA horizon (warning "EPA horizon = 24 isn't large enough").

## 2026-10-03: GPU training on Colab for the two-arm robot
**Goal:** owner: a strong, fast training setup on Google Colab with the two OpenArm arms and the hands (focus on the hand; the arms move it), using the latest research. Built by an agent team: researcher (Sonnet), env port (Opus), laptop bridge (Sonnet), trainer + notebook (Sonnet).
**Setup:** research note `research/ai/gpu-training-research.md`. Code in `software/tendra/gpu/`: `export.py` (bundle v2), `grasp_env_jax.py` (two-arm `TendraGrasp`), `train_brax.py` + `curriculum.py` + `stagger.py` + `rollout_video.py`, `policy.py` (numpy-only Brax policy for the laptop). Kit + notebook: `sim/colab/make_train_notebook.py --run gpu3` → `runs/colab/tendra_gpu_kit_d5308291.zip`, `train_grasp_gpu.ipynb`. Pins: jax[cuda12] 0.9.2, brax 0.14.2, mujoco/mjx/mujoco-warp 3.14.0, warp-lang 1.17.0, playground 0.2.0.
**Result:**
- GPU env vs CPU env on 276 states along scripted grasps (both hands): actor obs ≤ 2e-7, reward ≤ 4.4e-6, touch flags identical, opposition differs in 1 state. JAX arm IK vs `ArmIK`: joints ≤ 1e-5 rad. Replaying the scripted grasp in Warp with the JAX IK lifts the cylinder 9.7 / 7.9 cm (right / left).
- Brax policy on the laptop (`BraxPolicy`) vs real Brax inference: max diff 9.5e-7.
- New in training: adaptive curriculum in 8 M-step chunks (objects → penalties → start mix → DR), three start kinds (normal / near / demo), `dr_level` (mass, per-world friction, obs noise), staggered resets, Playground LEAP PPO settings (the search summary had them wrong; checked in the source) with a LayerNorm critic, envs picked from GPU memory, compile caches on Drive, time budget, NaN rollback. The old driver used `num_resets_per_eval=0`, so each phase had only 2,048 distinct start states; now 1.
- Bugs fixed on the way (CPU env too): the left hand's `spawn_xy` and contact points were in world coordinates but compared with mirrored ones: 10/30 left episodes failed at step 1 and the left hand never got opposition (0/4 vs 4/4). Object friction below the hand's 0.8 had no effect (MuJoCo takes the larger one); objects now have contact priority. The lite meshes were simplified per hand (5 of 54 pairs differed); the left ones are now reflections. A step-by-step left/right test guards all of it.
- Tests: normal suite 354 passed; GPU suite 12 passed on the laptop CPU (`uv run --group gpu pytest -m gpu`); the training smoke (4 curriculum chunks, save, npz export) ran end to end on the CPU from a kit exported before the object-priority change; the rerun on the final kit was stopped by low laptop memory (the notebook's smoke cell runs it on Colab first).
**Not checked:** speed on a real GPU with both arms simulated (Warp has no sleeping, so the idle arm costs compute), EGL video on Colab, whether staggered resets help here. Not done: size and servo-gain DR on the GPU; curriculum changes recompile (~5 min on a T4).
**Conclusion / next:** owner uploads the kit and runs the notebook (T4 free, L4 better). Note the steps/s and success curve; compare with the floating run (77% at 11 M). Then the ideas in the research note (DemoGrasp-style residual on the scripted grasp, FlashSAC).

## 2026-10-03: Journey page on the website
**Goal:** see the road taken (hardware, software, AI, and the dropped paths) as one picture.
**Setup:** `website/content/journey.json` (done and dropped steps only, 5 lanes, a `why` and `lesson` for each dropped idea), `JourneyMap.tsx`, `JourneyDays.tsx`, `JourneyDropped.tsx`, route `/journey`, nav and sitemap entries, link from the homepage roadmap. Also fixed `roadmap.json` (4-joint thumb).
**Result:** typecheck, lint and build pass. Checked in Chrome on desktop. Phone layout, dark theme and reduced motion are not checked yet.
**Conclusion / next:** keep `journey.json` in step with this log. Run the design, accessibility and code reviewers before committing.

## 2026-10-03: DIP linkage modelled in Fusion
**Goal:** model the rigid PIP→DIP bars in the "Tendra Hand V1" design.
**Setup:** `TendraHandV1.py` stage `linkage` (run through the Fusion MCP; the call timed out but the stage finished).
**Result:** `<finger>_link_plate_a`, `_plate_b` and `_bar` for index, middle, ring, little (bar 21.8 / 24.9 / 23.9 / 17.7 mm), rigid as-built joints to the phalanges, pegs cut into the phalanges. Interference check: 0 collisions in all four fingers.
**Conclusion / next:** the design is not saved or exported yet. Still open in CAD: thumb routing, palm/forearm rebuild for 16 servos (the old DIP servos are still in the design), then re-export and re-run `mirror_export.py` and the converters. Print one index finger to test the linkage.

---

## 2026-10-02: Two arms, a mirrored left hand, no floating hand
**Goal:** owner: "remove the floating hand, this is the training standard now; make the left arm so we have 2 to train it", and a model with both hands like a human, starting with one hand each. Not to start training ("just make it ready").
**Result:**
- Left hand by exact reflection (`hardware/cad/mirror_export.py` → `v1_export_left/`, STL winding reversed; converters take `--side`). Same tendon lengths, limits and masses; fingertips mirror to 0.0 mm (the tip site is now the cap centroid, mirror-safe). Left wrist: `forearm_rot` and `wrist_dev` axes negated. Tested in `sim/tests/test_v1_left.py`.
- One model with both OpenArm arms (`tendra.arm`, `right_`/`left_` names; left J1-J3 sign-flipped so equal angles = mirrored posture). IK runs on a bare kinematic copy (`ik_model`, 0.2 ms, matches the full model).
- `GraspScene` has two arms; the resting one sleeps in the physics. Scripted grasps lift objects with either hand (about 29/30 each). `scene.canon_*` mirror functions map the left hand to the right, so `GraspEnv` (`hands="right|left|any"`) gives the same 141-dim observation for a mirrored left episode (tested; it needed the cube's spawn yaw mirrored too).
- Earlier arm-only run `arm_try1`: 400k steps, about 87% success.
- Disabled until ported (owner's choice): webcam grasp teleop (stub) and the GPU path (clear error).
**Conclusion / next:** no training started. Next: a first two-arm run (`train_grasp.py --hands any`), then one model that controls both hands at once, then port the GPU path and the teleop.

## 2026-10-02: Training the hand on the arm (grasp scene + RL with `--arm`)
**Goal:** the owner has no arm hardware and won't for a long time (probably an own arm later), so the arm is a sim stand-in to train the *hand* on realistic wrist motion. Make it a drop-in: same policy action, swappable arm.
**Result:**
- `tendra.arm.ArmIK` (damped least squares on a private data copy): wrist pose → 7 joint targets, any model/joints/site. The first version missed by 3-5 mm (damping 0.05 + rest pull biased it); damping 0.01, rest gain 0.2 → 0.1 mm.
- `SceneConfig(arm=True)`: OpenArm pedestal behind the table, hand hangs from the elbow, the scene API is unchanged (`wrist_frame`, `wrist_velocity`, `drive_arm`, `arm_positions`...). Gravity compensation on the arm: without it the servos sagged 5 mm under the hand.
- Geometry measured with IK over the scripted grasp's path: with OpenArm's shoulder height (0.30 m above the table) and the elbow straight down, objects beside the hand were out of reach (one 10° of adduction in J2). Starting with the elbow out 20° and the forearm twisted back 20° (keeps the thumb up) widens it to x -0.10…+0.14 m, y -0.08…+0.12 m. A level forearm can't put the wrist below ~5 cm, so the cube and ball need `ARM_GRASP` (8° pitch, +1 cm): cylinder 20/20, cube 18/20, ball 20/20 scripted grasps lift.
- Step response of the arm: ~30% overshoot, settles in 0.3 s; the same at 2 ms and 4 ms physics (stable for the 4 ms RL step).
- `GraspEnv(arm=True)`: obs + 14 (arm angles, speeds), `arm_limits` penalty, target orientation lead 0.3 rad, arm workspace box. ~300 env steps/s vs ~470. `train_grasp.py --arm` trains (smoke run OK, 2,048 steps), `eval_grasp.py` reloads the arm config from the checkpoint, `--record` adds the 7 arm joints to the dataset state/action (30 values; replay into images works).
- 33 new tests (`test_scene_arm.py`, `test_grasp_env_arm.py`, `test_rl.py::test_train_with_the_arm`).
**Conclusion / next:** run a real arm training (compare success with the floating run at equal steps; watch whether the cube/ball reach stage works from the low spawn), then the GPU path and a mirrored left hand for two arms. Webcam teleop with the arm needs a new home pose (the current one, palm to the camera with fingers up, is unreachable).

## 2026-10-02: Arm for the sim: OpenArm shoulder + elbow, Tendra forearm, wrist and hand
**Goal:** put the V1 hand on a real arm model for AI training (owner: use OpenArm's shoulder and elbow, design our own version later; the hand/forearm needs a wrist joint).
**Decisions (owner):** forearm twist + 2-way wrist (7 DOF per arm, like a human and OpenArm); the 32 strands cross the wrist in **PTFE sheaths through a hollow wrist centre**; one right arm first.
**Setup:** OpenArm v2 MuJoCo model (`openarm-mujoco` 2.3.0, Apache-2.0, a dependency, not copied into the repo). Its J5 (forearm twist) motor sits at the bottom of the elbow link, 95.5 mm below the elbow; from J5 to their wrist is 120.5 mm. Our forearm (servo pack) is 123 mm, so it replaces OpenArm's forearm almost 1:1.
**Result:**
- `sim/convert_v1_wrist.py` → `sim/models/tendra_hand_v1_wrist.xml`: `forearm_rot` (± 90°, OpenArm J5 values), `wrist_flex` (−60…+70°) and `wrist_dev` (−30…+20°) on a gimbal whose axes cross at the wrist centre, in a 20 mm gap (like the carpal bones). Wrist actuators and the 50 g gimbal are placeholders.
- Every servo strand goes through one site on the wrist centre (the sheath ideal). Measured: wrist and twist change strand lengths by < 1e-9 m, and a closed hand's finger angles move < 1° while the wrist bends. Friction in bent sheaths is not modelled.
- `tendra.arm`: OpenArm pedestal, right arm J1–J4 (renamed `shoulder_pitch/roll/yaw`, `elbow`), left arm and right forearm/gripper removed, the wrist model bolted to J5's flange (thumb forward, palm facing the body). 5.0 kg, 23 actuators. Poses `rest` and `ready` (elbow 90°: wrist 0.23 m forward, 0.48 m up) are contact-free and hold within 1.2°.
- Known limits: the arm is longer than OpenArm's, so hanging straight down the thumb touches the pedestal (`rest` holds the arm 10° out). Above ~55° wrist flexion with radial deviation, the thumb base hits the forearm: the servo box (91 × 85 mm) is wider than a human forearm.
**Conclusion / next:** drive the arm from the grasp scene / RL env (IK from a wrist target to the 7 joints), then the bimanual pedestal with a mirrored left hand. Hardware: design the hollow gimbal, choose wrist actuators, slim the forearm.

## 2026-10-02: DIP coupling by a rigid linkage instead of a tendon
**Goal:** pick the best mechanism to couple each finger's DIP to its PIP (owner's question).
**Options compared:**
- **Coupling tendon** (what the sim had): an exact ratio, but 2 strands per finger to pretension. Creep and slack make the fingertip loose, and the DIP has no servo to take the slack up.
- **Rigid four-bar linkage:** one bar per finger crossing the middle phalanx. Pin A on the proximal phalanx (back side of the PIP), pin B on the distal phalanx (palm side of the DIP). Nothing to tension, no creep, and a broken bar is easy to swap.
**Result:**
- With pins at 90° (straight up and down), the linkage is very uneven: the DIP stalls at large PIP angles (27° at PIP 90°).
- `hardware/cad/dip_linkage.py` searches each finger's pin radii and angles under these rules: bar inside the phalanx (|y| ≤ 5.5 mm), ≥ 2 mm from both axes, bar-to-crank angles ≥ 30° (no toggle).
- Every finger lands **within 0.6° of 0.75 × PIP over −5…95°**. All four get nearly the same pins: A ≈ 3.5 mm @ 27–36°, B ≈ 4.5 mm @ −78…−81°. Bars: index 21.8, middle 24.9, ring 23.9, little 17.7 mm.
- The sim uses the fitted quartic curve in the joint equality. The bar is a passive tendon whose length stays at the design value: 0.003 mm spread at random poses.
- The first sim version was 0.1 mm off. The pin frame used `w`, which leans 1.4° toward the phalanx's centre of mass; it is now built square to the PIP-DIP line.
- All tests pass. The hub, coupling strands and DIP drum are gone from the model (36 tendons now).
**Conclusion / next:**
- Linkage chosen (owner, 2026-10-02).
- In Fusion: pins of 1.5 mm steel (or a bent 1.2 mm steel wire bar), bar beside the PIP drum groove (or two thin bars), and slots in the middle phalanx base for the bar's swing.
- The 4.5 mm hub and crossing holes from yesterday's plan are dropped.

## 2026-10-01: Decision: V1 goes to 16 servos (DIP coupled to PIP), 5 mm spools, 7 mm knuckle drums
**Goal:** act on the state-of-the-art research (`research/references/hands/README.md` §5).
**Decisions (owner):**
- **Each finger's DIP is coupled to its PIP by a passive coupling tendon.** The DIP drum and its two strands stay, but they are anchored in the proximal phalanx and wrap a fixed hub on the PIP axis. DIP angle = (r_hub / r_dip) × PIP angle. Start at 0.75 (hub r 4.5 mm, DIP drum r 6 mm), human-like; it's one number to change. Shadow, ORCA, LEAP and Tesla all couple the DIP.
- **The thumb IP stays independent.** V1 = **16 servos** (4 fingers × pip, mcp_flex, mcp_abd + 4 thumb), still 20 joints.
- **Spool radius 5 mm on every servo** (one spool part). Finger knuckle (mcp_flex) drum groove at **14 mm diameter (r 7)**, the most that fits. Servo/joint ratio: mcp_flex 1.4, cmc_rot 1.5, others 1.2.
- **Keep the SCS0009** for now (cheap). Expected fingertip force ≈ 4.7 N at stall (was 3.4 N); silicone pads cut the needed force ~3×.
- **Bearings are already on both sides of every joint** (the research's best option for smoothness).
**Next:** implementation plan (firmware, Python, sim, router, CAD), then step-by-step changes with tests.

**Implemented the same day (commit c430c67), everything except the Fusion CAD:**
- **Router:** 32 strands and 16 servos. The finger `mcp_abd` servos moved to the free deeper back slot (`B2`): from the shallow slot, the index abd strand bent at r 14.7 mm, under the 15 mm rule. Min bend is now 17.0 mm.
- **Firmware 0.4.0:** 16 servos, new IDs, `servo_per_joint` 1.4 / 1.5 / 1.2. `thumb_cmc_rot` needs 210 servo degrees, so its `zero_ticks` is 665, not 512. A new host test checks that every joint's range fits inside 0…1023 ticks. 298 checks pass; both builds pass.
- **Sim:**
  - **Physics:** a joint equality (`dip = 0.75 pip`).
  - **Geometry:** passive coupling strands. Their length stays constant along DIP = 0.75 × PIP, to 0.0000 mm at 200 random poses, which proves the hub/drum geometry gives the ratio. Driving the PIP to 80° moves the DIP to 60°.
  - **MuJoCo note:** wrapping a 4.5 mm hub over a 100° range is fragile. With the side site at 45°, the wrap flipped sides at large bends. A sweep found that a side site straight out on the strand's own side, with the crossing point 8 mm along the middle phalanx, works at every angle.
  - **Fixed:** an old bug in the `fist` keyframe. Its qpos was in actuator order, so `index_mcp_abd` got 60°.
- **tendra:**
  - `HandSpec.couplings` / `all_joint_names` / `expand()`. `SimHand.set_positions` also sets the DIPs.
  - `RealHand` refuses firmware that reports 20 joints.
  - Retargeting fits each finger with the coupling. It puts the robot tip closer than a free fit with the DIP dropped (tested).
- **Scene, synergies, RL:** 16 finger values; dataset frames are 23 (was 27). Old datasets and synergy files are refused with a clear error. Old `runs/` checkpoints and GPU export bundles don't fit any more.
- **Tests:** all 245 pass. The `test_grasp_env` reward test picked "fingers closing" from control column 2, which is now `index_mcp_abd`; it now looks the joint up by name.
- **Still to do (Fusion, with the owner):**
  - 5 mm spools (tie hole inside the 4.8 mm groove floor)
  - 7 mm groove on each finger's MCP drum
  - 4.5 mm hub + tie holes on each proximal phalanx
  - crossing holes in the middle phalanx
  - forearm with 16 servos
  - re-export, then re-run `convert_v1.py` and remove the converter's skip of the old DIP servo parts

## 2026-10-01: STS3032 datasheet check
**Goal:** does the Feetech STS3032 sense current/force, as a candidate next to the HLS3606M?
**Setup:** official datasheet STS3032 A/0 (2020-06-08, via Switch Science), shop listings.
**Result:**
- Feedback per datasheet: load, position, speed, voltage, temperature. Current is **not** listed; shops claim a current reading (6.5 mA/unit), unverified.
- Modes: position, closed-loop speed, open-loop speed, step. **No constant-current (force) mode.**
- Gear 1:205, 20.6 g, 25T / 4.95 mm horn: the same mechanical numbers as the HLS3606M (likely the same hardware with different control firmware; not confirmed).
**Conclusion / next:** the HLS3606M stays the pick for the MCP and thumb joints, since only it has the constant-current mode. If an STS3032 is bought, read its present-current register on the bench to settle the current question.

## 2026-09-30: State-of-the-art hands research (1X NEO, humanoids, open-source hands)
**Goal:** find out how the leading hands (1X NEO, Tesla, Figure, ORCA, LEAP, Aero Hand, Shadow…) work, and what makes Tendra smoother, stronger and better.
**Setup:** six parallel research agents (1X, humanoid companies, dexterous/open-source hands, tendon mechanics, sensing, actuators/control) and a fact-check pass against datasheets, papers and repos. Web tools failed for part of the run; unverified claims are tagged in each report. Overview and plan: `research/references/hands/README.md`.
**Result:**
- Tendra V1's layout (forearm motors, one antagonistic loop per joint, tendons on the joint axes) matches 1X NEO and Tesla V3. Halodi/1X's patent WO2018149499A1 uses the same two-cable-per-joint scheme.
- Strength is the main gap: ~3.4 N fingertip (stall) vs ~80 N human tip pinch, 45 N for NEO, ~12 N for Aero Hand Open.
- Feetech HLS3606M: 0.59 N·m at 6 V, current feedback and a constant-current mode, 23 × 12 mm like the SCS0009 (+2.25 mm tall, 25T spline, own memory table). Aero Hand Open already uses it in a tendon hand.
- Firmware check: goals go out at 50 Hz with a fixed goal speed of 600, and each servo's feedback is read only every 40 ms. This likely causes stop–go motion; fixable for free.
- 0.4 mm nylon mono stretches roughly 15× more than 50 lb UHMWPE braid (0.36 mm).
- Printed-edge friction can cost ~70 % of DIP force in a fist.
- The SCS0009 pot is rated for only 100 k cycles.
**Conclusion / next:**
- Do now: firmware smoothness (100 Hz, per-servo goal speed, jerk filter, register tuning), braid tendon on V0, bench tests (friction, stretch, fingertip force, cycles).
- Owner decisions: test 1–2 HLS3606M on the V0 index MCP; DIP–PIP coupling (sim first); MCP drum 7.5 mm / spool 5 mm.
- Commercial hands checked: Shadow = 20 forearm motors + 40 Spectra tendons, one agonist–antagonist pair per spool (Tendra's scheme), DIP–PIP coupled. Fingertip force: Inspire 10 N, PSYONIC 9.3 N pinch, Wuji 15 N, Sharpa Wave 20 N. Allegro, Tesollo and Schunk are still unverified.

## 2026-10-02: First GPU training run: 77% grasp success in 49 minutes
**Goal:** train the grasp policy on a free Colab T4 with MuJoCo Warp + Brax PPO (`software/tendra/gpu/`, notebook from `sim/colab/make_train_notebook.py`).
**Setup:** `TendraGrasp` (JAX twin of `GraspEnv`: same actions, reward and observations; contacts from MuJoCo contact sensors; power grasp only), 2,048 parallel hands, Brax PPO (policy 256-256-128, critic 512-256-128 on privileged obs), phase A = cylinder, 50% demo starts, penalties at 30%. Hand: the old 20-servo V1. Stack: mujoco 3.14, warp-lang 1.17, brax 0.14.2, playground, **jax 0.9** (brax 0.14 breaks on jax ≥ 0.10).
**Result** (run `gpu1`, evaluation = normal starts without demo help):

| Steps | Minutes | Success | Mean lift |
|---|---|---|---|
| 3.7 M | 20 | 0% | 0.05 cm |
| 5.5 M | 27 | 29% | 1.3 cm |
| 7.3 M | 34 | 63% | 3.8 cm |
| 11.0 M | 49 | **77%** | 9.0 cm |

~4,000 env steps/s including learning. The free session then disconnected (weights saved on Drive at 11 M). For comparison, the laptop's CPU run reached 7% at 0.27 M steps after hours.
**Bugs found afterwards:** (1) the bundle export called `scene.reset` *after* making every object collide and float, and the reset switched that off again: cube and ball fell through the table and the cylinder got gravity twice (the run trained with a 2–4× heavy cylinder; it still learned). Fixed (reset first, then configure, plus an assert). (2) Python output through `| grep` in Colab was block-buffered, so no progress showed; now `python -u` + `grep --line-buffered`.
**Conclusion / next:** GPU training works and is ~10–25× faster than the laptop. The hand changed to 16 servos (DIP coupled to PIP) on 2026-10-01, so the next run (`gpu2`) starts fresh with a new bundle (`tendra_gpu_kit_<hash>.zip`; the hash in the name stops Colab from reusing a stale kit) and goes through all three phases (cylinder → all objects → full penalties).

## 2026-09-30: GPU physics check: MuJoCo Warp runs the grasp scene
**Goal:** can the grasp scene run on a GPU (for 10–100× faster RL), before porting anything?
**Setup:** mujoco-mjx 3.14 with both backends, tested on the laptop CPU (no NVIDIA here): `uv run --with "mujoco-mjx==3.14.*" --with "jax[cpu]" --with warp-lang --with mujoco-warp ...`; nothing added to the project's dependencies.
**Result:**
- **MJX (JAX backend): not usable as is.** The model loads, but stepping fails: cylinder–box collisions are not implemented (the cylinder on the table box). A plane table would fix that one; there may be more gaps.
- **MuJoCo Warp (NVIDIA Warp backend): works.** Same result as CPU MuJoCo within 0.0001 rad over 100 steps, and replaying the scripted grasp lifts the cylinder 10 cm like on the CPU; 4 parallel worlds all lift. Needs bigger contact buffers than the default: `naconmax` is for *all* worlds together (96 per world), `njmax` 600 per world.
- Speed is unknown until it runs on an NVIDIA GPU: `sim/colab/make_bench_file.py` writes `runs/colab/tendra_warp_bench.npz` (compiled scene + one grasp, 3.7 MB) and a Colab notebook that measures control steps/s for 256/1024/4096 hands on a free T4.
- **Colab T4 benchmark (free GPU, 2026-10-01)**, the whole run is the contact-heavy grasp-and-lift phase, 12 substeps per control step:

  | Parallel hands | Control steps/s | Compile | Lifted |
  |---|---|---|---|
  | 256 | 2,966 | 291 s (first, incl. Warp kernels) | 100% |
  | 1,024 | 6,146 | 14 s | 100% |
  | 4,096 | 7,055 | 45 s | 100% |

  The laptop trains at ~270 steps/s on average and manages ~150–200 per core while holding an object, so the T4 is **~25× faster**. It saturates around 4,096 hands; physics for 5 M steps ≈ 12 min instead of ~5 h.
**Conclusion / next:** worth it. Port `GraspEnv` (reward, observations, resets in JAX) and PPO to a JAX + MuJoCo Warp version that trains on Colab, checked against the CPU env.

## 2026-09-29: Grasp RL: the hand learns to grasp by itself (system built)
**Goal:** a robust training system in which the simulated V1 hand learns to pick up objects on its own, in a human-like way, as the next AI step after teleop demos.
**Setup:** `tendra.grasp_env.GraspEnv` on the grasp scene (20 Hz control, 4 ms physics) → PPO (`tendra.rl`, PyTorch 2.14 CPU, added as the default `train` group) with 32 envs in worker processes. Design, research basis and sources: `research/ai/grasp-rl.md`.
- Action = wrist velocity + 6 hand synergies (close, oppose, spread, hook, roll, thumb curl; "close" = the scripted power grasp) + a penalised per-joint residual. `sim/fit_synergies.py` fits synergies to teleop demos instead (PCA).
- Reward: object into the power-grasp zone with the palm facing it, fingertips to its surface, thumb + fingers touching, opposition (contacts on opposite sides), lift, hold 0.5 s at 6 cm = success. Penalties: action change, residual, servo force, pushing/tilting the object, hand on the table; knocked over / pushed away = fail.
- Asymmetric critic (contact forces, clean pose, mass, friction), domain randomisation (size, mass, friction, servo stiffness, pose noise), demo-state starts from scripted grasps (43/60 succeed: cylinder 20, ball 20, cube 3) or teleop datasets, curriculum over objects, demo help and penalty strength.
**Result:**
- Physics sets the speed: a free hand ~2 ms per control step, a held object ~5–7 ms (MuJoCo timers: ~⅓ collision narrow phase, ~⅓ kinematics incl. 40 spatial tendons, ~⅕ solver). Fewer solver iterations (≤ 20) or pyramidal cones make the grip slip, and disabling finger self-collision loses the grasp, so full fidelity stays. 4 workers use only ~50% of the CPU (4 cores / 8 threads); 7 workers use the hyperthreads.
- Run try1 (full penalties from the start, 0.13 M steps): it learned to *hold* from demo starts (17–50% success), but from a normal start it lifted the hand up and away. Touching nothing was the safest score (a toppled cylinder cost −1 every step for the rest of the episode). Fixes: penalties start at 30% and grow with success, a wide + narrow reach term (pulls from 20 cm away), knocked over = one-time fail.
- Run try2 (with the fixes, 7 workers, ~270 steps/s): after 0.09 M steps it holds from demo starts 60–68% of the time; from normal starts it now goes down toward the object (closest 0.9 cm from the grasp zone) instead of fleeing, no grasp yet. Update: stopped at 0.55 M steps (laptop low on memory). At 0.27 M it grasped from normal starts 7% of the time, then fell to 1% by **reward hacking**: success ended the episode and with it the per-step holding reward, so hovering just below the success height scored more. Also one physics blow-up launched an object kilometres. Fixed: success no longer ends the episode, a blow-up guard, and workers no longer import PyTorch (~630 → ~410 MB each). Lesson: every way an episode can end changes what the policy wants.
**Conclusion / next:** the system works end to end (22 new tests: env, synergies, PPO bandit, GAE, curriculum, workers, train + resume). Grasping from scratch needs long runs (10–50 M steps ≈ overnight on the laptop, or a many-core cloud machine). Next: long run on the cylinder, then teleop demos as demo starts, then RL teacher → vision student.

## 2026-09-29: First real-hand test setup (V0 index)
**Goal:** drive the printed V0 index finger from sliders and from webcam teleop.
**Setup:** ESP32-S3 on COM4, 4 × 28BYJ-48 + ULN2003 on the index. Motor 3 (`index_mcp_flex`) is wired to **8, 14, 46, 9** (was 8, 3, 14, 9 in config.h; GPIO 3 is now free). New `software/tendra/calibration_v0.json` + `tendra.calibration`: scales and speed are sent on every connect by `sim/twin.py` / `sim/teleop.py`, because the firmware forgets `K`/`V` on reset. Start values: 389.2 half-steps per joint rad for all 4 index joints (6 mm drum / 10 mm spool estimate), 1 rad/s, 3 rad/s².
**Result:** firmware built and flashed; the board answers `I`/`S`, nothing moves at boot. Motor directions not checked yet.
**Update:** at 389.2 the joints moved too little (owner: "about 2× more"), so all 4 index scales are now **778.4** steps/rad (motor turns ~1.2× the joint angle). Either the drum lever arm is larger than 6 mm or line stretch/slack eats part of the motion; measure per joint.
**Conclusion / next:** check each motor's direction with a small raw move (set `invert` in config.h where needed), then measure real steps/rad per joint and update the JSON.

---

## 2026-09-29: V0 index knuckle bends easily but extends hard; 5 mm spool
**Goal:** owner: on the real V0 prototype, the index MCP (3rd joint from the tip) is hard to drag: it bends easily but extends hardly. Make it easier and able to pull harder and grab things.
**Setup:** the printed geometry (the joint-zero STEP from commit 8a004b5, before the pinch-point changes), sliced at the MCP drum with `research/experiments/2026-09-27-index-pinch/mapper.py`; firmware `include/config.h`.
**Result:**
- The printed index still has the old knuckle routing. The MCP's own loop runs on a drum of r ≈ 5.7 mm, and below it the strands squeeze through a ~4.5 mm funnel in the knuckle base; the PIP/DIP strands cross the knuckle in a slot open to the palm, not on the axis. So moving the knuckle changes their length (coupling) and drags them over funnel edges. That's the likely reason extension is hard; the on-axis version (TendraIndexPinch / TendraPipPinch) is designed but not printed.
- The motor side is weak too: 800 half-steps/s default (near the 28BYJ-48's top speed, where its torque collapses), coils released after 1 s (a grasp isn't held), 10 mm spool (~3 N of tendon pull).
- Suggested test: `R`, loosen the PIP and DIP loops at their spools, move the knuckle by hand. Easy now → the pass-through tendons (print the updated index). Still hard → the knuckle's own loop (tension, funnel friction).
- **Made (owner's pick):** `hardware/cad/spool_v0.py` → `hardware/print/v0/spool_r5.stl`, a 5 mm spool (2× the pull, half the speed): two grooves, tie holes, double-D bore; watertight, sections checked. Not changed (offered): slower default speed, a hold command, exporting the updated index STLs.
**Conclusion / next:** print the spool, re-calibrate the knuckle (about 2× steps per radian), and run the test above to see whether the updated index parts are needed too.

## 2026-09-29: V1 back to a 4-DOF thumb (20 DOF), thumb tendon lengths checked
**Goal:** owner: remove the 5th thumb joint that was added (`thumb_mcp_abd`, a hinge in the proximal phalanx), and make sure every thumb tendon keeps the same length at every thumb angle.
**Setup:** Fusion design "Tendra Hand V1" (stage `thumb_unhinge`), router, sim, firmware, Python.
**Result:**
- **CAD:** the prototype's one-piece proximal phalanx was recovered from the timeline (the hidden raw body), moved onto the V1 thumb's axes (135° about Y; its MCP and IP axes land exactly on the V1 axes, same bounding box as the hinged parts) and put back as `thumb_proximal`, with the `thumb_mcp_flex` and `thumb_ip` joints. The hinge parts and the `thumb_mcp_abd` joint are gone. No interference at q = 0; mcp_flex and ip swept clear over their ranges. Export: 64 parts, 20 joints.
- **Servo IDs renumbered 1–20** (owner's choice): middle 9–12, ring 13–16, little 17–20. Firmware 0.3.0 (`kNumJoints = 20`), both envs build, 333 host checks pass. Python `V1` spec, fake ESP32, scene, tests and the sim updated. The thumb's F3 servo slot is free now.
- **Tendon lengths:** new test `test_thumb_tendons_keep_their_length_at_every_thumb_angle` (sim/tests/test_v1.py) runs all 8 thumb strands over a 5 × 5 × 5 × 5 grid of the 4 thumb joints: length change from the other joints ≤ 1e-13 mm, loop length constant. This checks the model, where every crossing sits exactly on its joint axis.
- **Finding (physical routing):** the 2-D voxel map of the metacarpal (0.5 mm, from Fusion) shows its front half is thin (a central channel, top at z ≈ 13). The sheath loop can only arrive at the metacarpal at ~45° up-forward (a flatter entry gives < 10 mm bend radius over the cmc_flex range), and from there the tubes can't turn down to where the strands must run. The routing downstream of the tube stops is clear (ip strands in the central channel, crossing MCP through a 1.2 mm hole on the axis; mcp_flex strands straight to the MCP drum's sides), but getting the tubes there needs a reshaped metacarpal.
- Full test suite passes.
**Conclusion / next:** rebuild palm + forearm in Fusion from the 20-servo routes (the owner removes the old features by hand again), then decide how the sheaths enter the metacarpal (reshape it, or end the sheaths on the base).

## 2026-09-29: Thumb tendon routing, design study (V1)
**Goal:** close V1's last open routing item: get the 10 thumb strands from the bay floor to their drums.
**Setup:** Fusion design "Tendra Hand V1" via the Fusion MCP (read-only sections, 1 mm grid). Owner's choice: PTFE sheaths through the 2-axis thumb base, on-axis crossings further out. Details: `research/experiments/2026-09-29-thumb-routing/`.
**Result:**
- The thumb base is a frame (bottom plate, side walls, top arm, 4 mm pins top and bottom). The metacarpal sits right on the plate; the only free space is inside the frame, behind the metacarpal. The cmc_flex axis is 5.5 mm in front of the cmc_rot axis.
- **No path for sheaths** in the current base: anything crossing from the palm into the rotating frame is cut, except along the rot axis, and that's blocked by the solid bottom pin.
- **Bug:** the two `cmc_rot` strands rise vertically from the floor, parallel to the rot axis, so they can't turn the base. They must reach the drum groove horizontally. The MuJoCo model hides this with a virtual guide point on the palm.
- Two concepts: **A** rework the base (hollow bottom journal, tubes up the rot axis, room to loop them into the metacarpal, horizontal feed for cmc_rot); **B** an outside tube loop from the palm edge to the metacarpal (ORCA style, needs ~100 mm slack).
- Owner chose **A**. A 2D loop search (`sheath_loop_search.py`) sized it: with the base plate and bay floor lowered **4 mm** along the rot axis (no kinematic change), the tubes can rise up the hollow pivot, bow over and enter a boss on the metacarpal's top (just above the cmc_flex axis, 45° up-forward), with a worst-case bend radius of **15.5 mm** over the whole cmc_flex range (11.0 mm without lowering).
**Conclusion / next:** build in 6 tested stages (router → base → palm → metacarpal → on-axis holes → export + checks), listed in the experiment README.
- **Stage 1 done (same day):** the router now has the whole thumb base: hollow journal (bore Ø11.6), cmc_rot drum r 7.5 fed horizontally over a Ø3 pin in the palm (**servo_per_joint 1.25**, firmware and sim updated; sim ctrl is now the joint angle for every joint), cmc_flex drum over the rot axis with a Ø3 pin on a hanger, sheaths in 2 × 3 in the bore to a split boss on the metacarpal (loop bend ≥ 14.3 mm, no crossing), bare cmc_flex strands held under their mid-range position (≤ 0.25 mm length change over −100…40°). Thumb servos re-slotted (6 → F1, 7 → F2, 8 → B1). 13 new tests; full suite 191 passed.
- **Stage 2 done:** the owner removed the old palm/forearm features by hand (the bulk delete was refused by the permission check); `thumb_base`, `palm`, `forearm` rebuilt from the new routes. **Stage 3a:** cmc_flex drum on the metacarpal (`thumb_meta`). Checks: 65 parts, 0 interferences at q = 0; cmc_rot −100…40 and cmc_flex −13…80 swept clear. The sweep caught two contacts (hanger corner in the drum flange, metacarpal top at 130…150°), both fixed. Next: metacarpal socket boss + internal sheath channels.

## 2026-09-29: One place for project media
**Goal:** a single folder for photos and videos that the website, the READMEs and Claude can all use.
**Setup:** new top-level `media/` (`photos/`, `videos/`, `screenshots/`, `diagrams/`, `catalog.json`, git-ignored `inbox/`), `media/process_inbox.py` (Pillow), website copy via `scripts/sync-styleguide.mjs`.
**Result:** tested with a fake 4000×3000 phone photo with GPS, rotation and date in its EXIF data. It came out upright at 1500×2000, with no EXIF, named by the date it was taken and catalogued. The website copy lands in `public/media/`.
**Conclusion / next:** drop the first real photos of the V0 prototype in `media/inbox/` and replace the gallery placeholders.

## 2026-09-29: Easier reaching in grasp teleop
**Goal:** the owner's first try: grasping mostly worked, but reaching the object meant moving the real hand out of the webcam image or very close to it.
**Result:**
- **Why:** the sim wrist started 20 cm up, with the objects in front of it. The view camera looks down at ~25°, so reaching the table meant moving the real hand ~17 cm down in the image. At 0.5 m that puts the palm at the bottom edge. The start pose was also absolute: the operator had to hold their hand exactly at 0.5 m.
- **Changes:**
  - The hand starts lower and nearer the objects (home (0, 0.02, 0.15)).
  - Wrist gain 1.6× sideways and up/down, 2× toward/away from the camera (per-axis `gain` in `WristTracker`).
  - The first tracked frame is home wherever the hand is (`WristTracker.recenter()`); **E** re-centres at any time.
  - A comfort box on the camera image, with warnings near the image edges, closer than 0.30 m or farther than 0.85 m.
  - View camera closer (fovy 60).
- **Bug found:** at the lower home, the **forearm reaches ~10 cm in front of the wrist** (the servo pack is on the palm side; measured y -0.128 at home). A cylinder spawned against it was knocked over. Moving home back 5 cm leaves ≥ 1.5 cm clearance. `test_scene` now checks 20 spawns per object: upright, on the table, not touching the hand. The first test only tried one spawn per object and missed it.
- 222 tests pass.
**Conclusion / next:** owner re-tests reaching. Still open: the forearm/servo pack is bulky for low grasps, which matters for the real arm-mounted design too.
- **Follow-up (owner screenshot: real hand low, sim hand still high):**
  - The mirror mapping used the view camera's tilted axes (~30° down), so moving the real hand toward the webcam also lifted the sim hand, doubled by the depth gain. `view_basis` is now levelled: up = world up, toward the camera = horizontal.
  - The tracker followed the palm centre while the sim moves `hand_root` at the wrist, so turning the palm down shifted the sim wrist ~5 cm. It now tracks landmark 0, the wrist.
  - 222 tests pass.
- **Follow-up 2 (owner: real hand had to come too close to the webcam; the twin looked far away):** objects now spawn **beside** the hand (|x| 0.09–0.15 m, random side, at about the hand's depth) instead of in front of it. Reaching is then sideways + down, which a webcam tracks well, instead of toward the camera. (With the new 4-DOF thumb, the hand reaches forward to y -0.095 at home, so objects could not simply come closer in front.) The view camera is ~0.4 m from the hand instead of 0.48 m. The scripted grasp lifts the cylinder on both sides (6/6).

## 2026-09-29: Grasp demos in simulation: floating hand, wrist tracking, recorder
**Goal:** let the operator pick objects up in the sim (fingers alone can't: there is no arm yet) and record demonstrations for imitation learning.
**Setup:** built by three parallel agents with fixed interfaces, then integrated: `tendra/scene.py`, `tendra/wrist.py`, `tendra/dataset.py`, `sim/export_lerobot.py`, `sim/grasp_teleop.py`.
**Result:**
- **Floating hand.** `MjSpec.attach` puts the whole V1 hand (fixed parts, 21 joints, 42 tendons, actuators, excludes) into a free body `hand_root` at the wrist point, model (-33.5, 26, -30) mm. It is welded (solref 0.02/1) to a mocap target, an ideal arm that stands in for the real one. Tracking: a 7.8 cm move plus a 45° turn settles within 3 mm and 2° in 0.4 s; the hand sags 0.5 mm at home. Physics: implicitfast, elliptic cones, impratio 10, lite meshes.
- **Objects:** cylinder r 22 mm × 90 mm (50 g), cube 40 mm (40 g), ball r 28 mm (40 g); friction 1, condim 4. Spawn between the hand and the view camera.
- **Scripted side power grasp** (fingers 1.4/1.5/1.2 rad, thumb cmc_flex 1.2) lifts the cylinder 10 cm and holds it 2 s, with the **real SCS0009 limits** (actuators saturated at 0.095 N·m; about 30 N of total squeeze on 0.49 N of weight). It worked for all 7 spawn seeds tried. The forearm and servo pack hit the table in low grasps.
- **Wrist from the webcam:** MediaPipe's 3D landmarks carry the hand's rotation relative to the camera, so only the translation T is unknown. It is found by Gauss-Newton on the pinhole reprojection (42 residuals, 3 unknowns, palm points weighted 1, fingers 0.3), started from a weak-perspective guess. On synthetic hands with 2 px + 3 mm noise: sideways error median 1.8 mm (95 %: 5 mm), depth error 1.2 % (95 %: 3.7 %); depth jitter 2.3 mm after smoothing; 1.8 ms per frame. The view frame is a mirror (reflection); a real left hand matches the right robot exactly, a real right hand drives its mirror image. Clutch (W) like lifting a mouse. Unknowns: webcam FOV (62° assumed) and the user's hand size (MediaPipe assumes an average hand); both only scale absolute depth.
- **Recorder:** only the sim state is recorded (qpos, qvel, ctrl, mocap, state, action, landmarks, object pose), at 30 fps sim time, 38 µs per frame. Images are rendered afterwards by replay: one render costs ~25 ms here, too slow to do live. The compiled model is saved as `model.mjb` in each dataset (identical across builds, checked). Files are written atomically (temp + rename).
- **LeRobot export** tested for real: lerobot 0.6.1, dataset v3.0, needs `lerobot[dataset]`, AV1 video, serial encoding (the parallel encoder is ~20 s per episode on Windows). torchcodec DLLs fail on Windows, but PyAV takes over.
- **End-to-end test** without a webcam: the scripted grasp goes through the teleop recording code, is saved as a success, then replayed and rendered from both cameras into an MP4. 221 tests in total.
**Conclusion / next:** owner records ~50 demos (`uv run python sim/grasp_teleop.py`), then we export and train ACT on a free cloud GPU. Open: calibrate the webcam FOV, a per-user hand scale, and whether cube and ball are graspable by hand.

## 2026-09-29: Teleop screenshots: sideways angles, mirrored view
**Goal:** check the owner's three teleop screenshots (open hand, spread hand, rock sign; the owner used the **left** hand). They are in `media/inbox/` and are not committed: one shows faces (see `media/README.md` rules).
**Result:**
- Tracking looked solid (20–23 fps, 57–72 ms delay), and the rock sign came out roughly right.
- **Abduction reference was wrong.** Sideways angles were measured from each finger's wrist → knuckle line. On a human hand those lines fan out (index ≈ 37° in screenshot 2), so a spread index read ≈ 0° and fingers held together read as bent toward the middle. The robot showed the index and middle converging while the human's spread. Now every finger is measured from the palm's up axis, which matches Tendra (fingers parallel at `mcp_abd` = 0).
- **Abduction fades with flexion:** robot `mcp_abd` = human abduction × cos(MCP flexion), because the collateral ligaments stop sideways motion near 90° of knuckle bend. This also keeps curled fingers from converging into each other.
- **View:** the robot (a right hand) is shown mirrored only when a right hand is tracked, so it always looks like the hand in the mirrored camera image. Status text now sits on a dark bar; **D** shows every joint target in degrees.
**Conclusion / next:** owner re-tests: spread vs together, fist, and compares the D readout with their own hand.

## 2026-09-29: Fist bug fixed, more precise finger maths
**Goal:** the owner's test: closing the hand into a fist made every finger go straight, as if they bent backwards. Also make the joint angles more precise.
**Setup:** `software/tendra/retarget.py`; synthetic hands with known angles, random rotations, left and right hands, 2–3 mm Gaussian landmark noise (webcam-like).
**Result:**
- **Cause:** the palm side was found each frame from `sum(dir(DIP-PIP) - dir(PIP-MCP))`, the direction the PIP joints bend toward. In a fist the fingertips point back at the wrist, so that sum flips and the palm is taken to face the other way. Every angle becomes negative and is clipped to -5 deg ("straight"). Reproduced by a new test first (4/4 failing).
- **Fix: bend-axis cue.** For successive bones a, b: (a x b) . x = +sin(bend) on a right hand (x = thumb-side axis) for any bend from 0 to 180 deg, and negative on a mirrored hand. Summed over all 12 finger joints, it keeps its sign in a fist.
- **Palm plane:** least-squares plane (SVD) through the wrist and all four knuckles, instead of three points.
- **Finger model fit:** each finger is a small model (MCP = sideways, then flexion; PIP/DIP hinges; one bending plane). Gauss-Newton with light Levenberg-Marquardt damping fits (abd, mcp, pip, dip) to the PIP, DIP and tip landmarks, starting from the closed-form estimate or last frame's fit, whichever fits better. Analytic Jacobian, checked against finite differences. All four fingers are fitted in one batched NumPy computation. PIP/DIP in the closed form are now signed angles about the hinge axis, with the bones projected onto the bending plane.
- **Bone lengths:** running average (rate 0.05), since bones don't change length. Known lengths cut the error by a further 0.5–1 deg in simulation.
- **Precision** (3 mm noise, mean abs error, deg, [abd, mcp, pip, dip]): relaxed hand, direct [7.0 6.0 10.7 14.4] vs fit [5.9 6.1 11.2 15.2] (about equal); **fist, direct [13.6 6.5 9.8 13.8] vs fit [5.6 4.8 8.7 12.0]** (sideways error more than halved). The remaining error is noise on short bones (22 mm fingertip bone); the One Euro filter smooths it over time.
- **Speed:** a 1e-3 rad stop tolerance (far below the noise) and the batched fit give ~7.5 ms per frame for v1 (was 6 ms with the less precise method). Measurements earlier that day were distorted: Bambu Studio and Fusion 360 held the CPU at 100 %.
- Tests: 25 retargeting tests (fist regression, Jacobian vs finite differences, fit beats the direct estimate in a noisy fist, bend cue sign), 178 total.
**Conclusion / next:** owner re-tests the fist. Remaining limit: the robot's PIP stops at 95 deg, while a human fist reaches ~100–110 deg (clipped). Next precision step would be a temporal model (e.g. a Kalman filter on the joint angles with a motion model) instead of per-frame fits + One Euro.

## 2026-09-29: Faster hand model in teleop (drawing, not maths, was the bottleneck)
**Goal:** tracking now felt fast and accurate, but the MuJoCo hand lagged behind.
**Setup:** benchmarks on the i3-1125G4 with Intel UHD: MuJoCo 3.14 offscreen renderer and the passive viewer, v1 model.
**Result:**
- Cheap parts: kinematic pose update (`mj_forward`) 0.19 ms, physics 1.2 ms per 60 Hz frame, retargeting 6 ms.
- **Drawing was the problem.** One v1 frame (offscreen, 640×480): 2,050 ms with shadows and reflections, 770 ms without. Of that, the **42 tendons** are ~2,000 capsule segments at 28×16 slices each: hiding them gives 70 ms. The meshes have 238k triangles (palm 71k from the channels, forearm 56k, spools 34k). Simplified to 15 % (43k, `tendra.lite_model`, fast-simplification) plus tendons hidden: **21 ms**.
- **The CPU and integrated GPU share one power budget.** The hand network alone runs at 28 fps. With MuJoCo's viewer open and idle: 17 fps. Viewer + lite meshes + pose updates: **7 fps**. The cheaper each frame, the more frames the viewer draws (it redraws nonstop, with no rate cap in the API), and the more it throttles the CPU.
- Fix: teleop draws the hand itself next to the camera image (`tendra.hand_view`), only when the pose changed and at most 30 fps. Network speed with this view: 23–26 fps. Kinematic mode (joints set straight from tracking) by default, so the servo simulation adds no lag; `--physics` keeps it. The in-between gliding was removed: with readings at 20–28/s and drawing at ≤ 30 fps it only added ~25–50 ms of delay.
- A render costs ~20 ms no matter the size (240 px: 15 ms, 480 px: 20 ms), so it's a fixed GPU round trip, not pixels.
- Tests: `software/tests/test_lite_model.py` (same structure, masses and kinematics, < 30 % of the triangles). 170 passed.
**Conclusion / next:** measurements without a hand in view vary run to run (palm detection on every frame). Owner to re-test with their hand. If more speed is needed: a lighter hand-tracking model, or rendering in its own thread.

## 2026-09-29: Smoother webcam teleop
**Goal:** the owner's first live test worked (the twin follows their hand) but felt slow and laggy.
**Setup:** profiled each stage on the i3-1125G4 (v1 model).
**Result:**
- Everything ran one after another in one loop: waiting for a camera frame ~34 ms, network 20–45 ms, retargeting 6 ms, physics (v1: 0.25–0.65 ms per 2 ms step). So the whole loop, including the MuJoCo view, updated only ~10 times per second.
- Not the cause: the simulated servos (v1 reaches 90 % of a 60° step in 70 ms), the 1,966 hidden routing sites (not drawn), and the GIL (MediaPipe releases it; the main thread still gets ~600 turns/s while it runs).
- Fix: three threads. The camera grabs frames (`CameraStream`), a tracking thread runs the network and retargeting on the newest frame, and the main loop steps physics and syncs the viewer at up to 60 Hz with the latest targets, keeping sim time in step with wall time.
- One Euro filter 1.5 Hz / β 0.4 → 2.0 Hz / β 0.8: lag on a 1 Hz motion 67 → 33 ms, jitter at rest 0.34 → 0.35° (simulated noise).
- Measured (no hand in view, so the palm detector runs on every frame, the slowest case): main loop 41–46 Hz (was ~10), hand updates 18–21/s (was ~10), camera-to-targets delay ~65 ms. The app prints these numbers when it closes.
**Conclusion / next:** owner re-tests. If it's still not smooth: interpolate targets between hand updates, and check whether the webcam drops to 15 fps in dim light (auto exposure).

## 2026-09-28: Webcam teleoperation of the digital twin
**Goal:** move the MuJoCo Tendra hand with your own hand in front of a webcam (Stage A in `research/ai/roadmap.md`).
**Setup:** MediaPipe 1.0.1 Hand Landmarker (pretrained, float16 model, CPU) + OpenCV 5; `software/tendra/retarget.py`, `software/tendra/hand_tracking.py`, `sim/teleop.py`.
**Result:**
- **Fingers:** joint angles measured straight from the 3D landmarks. MCP flexion is the bone's elevation out of the palm plane; abduction is its direction within that plane; PIP/DIP are signed bends about the finger's hinge axis. Synthetic hands with known angles, in random rotations and as left or right hands, come back exact (1e-6 rad).
- **Thumb:** the Tendra thumb points straight out of the palm at q = 0, so it can't copy human angles. Damped least squares on the MuJoCo Jacobians matches the thumb's MCP, IP and tip (weights 0.3/0.6/1.0) to the human ones, scaled by MCP→IP→tip length. Scaling from the base was wrong: the two thumb-base axes don't meet, so base→MCP changes with the pose. A robot thumb pose fed back in is recovered within 1 mm.
- **Pinch:** when the human thumb and index tips are closer than 5 cm, the tip target blends toward the robot's index tip. From a cold start it reaches 1–4.5 mm in one frame. **Finding:** Tendra can only pinch with a curled index (an "O" pinch). With the index at (34°, 34°, 17°) the thumb gets no closer than 24 mm (v0 and v1), so the thumb's reach is worth a look in the next thumb revision.
- **Palm side:** MediaPipe's left/right label assumes a mirrored image, so it's the opposite on a normal webcam. We only use it as a first guess; the palm side comes from the direction the PIP joints bend.
- **Smoothing:** One Euro filter (min cutoff 1.5 Hz, beta 0.4). Calibration: press C with the hand open and flat.
- **Speed (i3-1125G4):** retargeting 3.7 ms (v0) / 6.1 ms (v1) per frame. The network takes 42 ms per frame while looking for a hand (~10 fps incl. camera). The first run's camera frame was dark (mean 11/255), so no live hand has been tracked yet.
- Tests: 17 new tests in `software/tests/test_retarget.py`.
**Conclusion / next:** owner's live test: check that the palm side is detected, that the MCP-flex zero is right after calibrating, and how the filter feels. Then record teleop sessions to the LeRobot dataset format (the first data for imitation learning) and try `--fake` / the real v0 hand.

## 2026-09-28: Embodied-AI research hub and the bimanual pole robot
**Goal:** start long-term research on the AI system that will control two arms with two Tendra hands on a pole, and gather resources and ideas.
**Setup:** new folder `research/ai/` (desk research, no experiments yet).
**Result:**
- **Body:** fixed pole (aluminium extrusion) with an optional linear lift, 2 × 7-DOF arms, 2 × Tendra V1 hands (left one mirrored), a head camera and one wrist camera per hand. About 59 DOF in total.
- **Brain:** four layers, like Helix / GR00T / π0.5: L3 language planner (~1 Hz) → L2 visuomotor policy (10–50 Hz, ACT / Diffusion Policy / VLA) plus RL skills trained in sim → L1 whole-body controller (IK, safety, 100–500 Hz) → L0 firmware (exists).
- **Main conclusion:** data is the bottleneck, not algorithms. Record everything in LeRobot format.
- **Stages A–E**, plus a benchmark ladder of 9 tasks. Start the AI stack now on a cheap SO-101 arm with a gripper, separate from the hand hardware.
- **Creative bets** (`ideas.md`): a kinematic-twin data glove, robot-free data collection, pretraining on your own egocentric video, fingertip force estimated from servo load through the tendon Jacobian, self-reset for overnight practice, an LLM that calls skills as tools, and co-design of the hand's shape in sim.
**Conclusion / next:** Stage A: maths block 1, LeRobot + ACT on a simulated task (free cloud GPU), and webcam (MediaPipe) teleop of the Tendra hand in MuJoCo. Open question: V1 weight vs. arm payload (weigh V1 once it's printed).

## 2026-09-28: New ultimate goal — a robot that does what humans do
**Goal:** widen the project's goal beyond a dexterous hand.
**Result:** the ultimate goal is now a robot that can do what humans do (cook, do chores, use tools) as well as a human, and that *understands* complex tasks instead of only picking things up. The hand stays the focus, since it's the hardest and most important part.
**Conclusion / next:** `docs/roadmap.md` now opens with this goal and gains two new phases: task understanding (VLA models, planning, recovery, learning from demos) and arm, body and real kitchen and household chores. Later the same day the phases were renumbered (owner): **Tendra Hand V1 is now Phase 2**, right after the V0 prototype (Phase 1), since V1 is the first real hand. The old "servo upgrade" and "full hand" phases merged into it; the V0 servo upgrade is dropped (V1 goes straight to servos). New order: 0 Foundation, 1 V0, 2 V1, 3 Mechanics + system ID, 4 Sensing, 5 AI control, 6 Vision + grasping, 7 Task understanding, 8 Arm, body and chores. The website says the same: roadmap title and new phases (`website/content/roadmap.json`), the goal on `/project`, the homepage lead, the site description, Getting started, and a new FAQ "What is the end goal?".

## 2026-09-28: Tendra Hand V1 — 5 fingers, 21 DOF, forearm servos, one channel per tendon
**Goal:** a full hand in the prototype's style: 4 fingers + a 5-DOF thumb, each joint on its own Feetech SCS0009, with every tendon strand in its own route through the palm and wrist to a servo in the forearm.

**Setup:** Fusion design "Tendra Hand V1" (a cloud copy of "Hand assebly"; the original is untouched), built in stages by `hardware/cad/fusion_scripts/TendraHandV1/`. Routes and servo layout from `hardware/cad/tendon_router.py` → `hardware/robot_description/v1_export/tendon_routes.json`. Research: `research/experiments/2026-09-28-full-hand/research.md`.

**Result:**
- **Fingers:** middle, ring and little are copies of the index. Only the plain, prismatic middle of the proximal/middle phalanx is lengthened or shortened, so joints, holes and tendon slots keep their size. Proximal/middle length vs index: middle +4/+3 mm, ring +1/+2, little −8/−4 (human ratios, Buryanov & Kotiuk 2010). Knuckles 19 mm apart, knuckle arc: middle +4 mm, ring +1, little −7.
- **Thumb 5th DOF:** `thumb_mcp_abd`, a hinge in the proximal phalanx in the index-knuckle style: two stub pins at the ends of the axis, a 1 mm slot on the axis for the pass-through tendons, a groove on the barrel as the drum. No interference at 0 and ±20°.
- **Palm:** full width (x −79…12, y 12.5…40, z −30…knuckles), knuckle posts copied from the index post. 42 channels: 6 mm of 1.2 mm bore at the entry (bare line, the step stops the tube), then 2.2 mm for a 1 × 2 mm PTFE tube along an S-curve (bend radius ≥ 15.7 mm) to the wrist. Index strands must go sideways beside the thumb bay (like the prototype).
- **Forearm:** 21 SCS0009 in two levels × front/back + one on a third level; shafts point inward, each deeper level sits closer to the centre, so every strand is a straight, unblocked line from the wrist to its spool (radius 6 mm, 1:1 with the 6 mm joint drums). Room on the third level for the ESP32-S3 and FE-URT-1.
- **Checks in Fusion:** 0 interferences among the 44 static parts; no interference of finger bases (±15°) or the thumb (whole −100…40° rotation) with the palm; all 42 strand centre lines clear from entry to spool (sampled every 0.5 mm). Two issues found and fixed: thumb spools hit the forearm wall (column pitch now 16 mm, flange radius 7.5 mm), and a leftover old thumb body.
- **Tests:** router 12 tests (wall ≥ 0.8 mm between channels, bends, clear lines, servo fit); MuJoCo v1 (`sim/convert_v1.py`): coupling between joints 5.6e-10 mm/rad, own-joint moment arm exactly ±6.000 mm, loop length constant to 2e-13 mm, tracking ≤ 0.31° with gravity, no contacts open/fist. Full suite: 148 passed. Firmware: both envs build, 356 SCS host checks pass. Nothing tried on real servos yet.

**Conclusion / next:**
- Known limits: fingers can only adduct ~4–5° toward a straight neighbour (8 mm gap); index strands bend up to 56° entering the palm (friction; consider a metal pin or PTFE guide there); thumb internal routing (on-axis crossings) is still open; the thumb-metacarpal/palm contact is excluded in the sim (convex hull), so the real contact at cmc_flex ≈ 80° is missed.
- Forearm is 85 mm thick (servos front and back); a slimmer layout would need idler pulleys or Bowden tubes.
- Next: print a test finger + palm section to check the 1.2/2.2 mm channels and PTFE fit, buy SCS0009 + hub board + 5 V ≥ 15 A supply, measure the real spline/tab sizes, pretension study.

---

## 2026-09-28: Real hand model on the website
**Goal:** replace the placeholder hand on the homepage with the real CAD, spinning with the scroll.
**Setup:** `hardware/cad/Hand assebly.step` → `website/scripts/step-to-glb.py` (OpenCascade via `cadquery-ocp`, `RWGltf_CafWriter`) → `website/public/models/hand.glb`.
**Result:**
- The first export had one mesh per CAD face (~700 meshes) and froze the browser. `SetMergeFaces(True)` gives one mesh per part: 9 meshes, ~13k triangles, 0.4 MB.
- Fusion's STEP (Z-up, mm) converted to glTF Y-up already matches the site frame: fingers +Y, thumb out toward +Z, palm plate toward −X.
- The homepage timeline now turns the hand one full turn per story section, linearly with scroll.
- Rigging (same day): the STEP and the URDF export share the design frame. Every STEP part's bounding box matches a MuJoCo body to <0.1 mm, so the script matches them automatically and adds joint nodes at the URDF pivots, using the MJCF axes (already flipped so positive = closing). Checked by posing the GLB offline: the index curls toward the palm and the thumb swings across to it. The hand lab shows the bend and the joint labels.
- The site's `thumb_cmc_rot` range was 55°; lowered to the real +40° limit.
**Conclusion / next:** the real model now drives every scroll effect. The STEP must stay in sync with the URDF export (same Fusion design), or matching fails loudly.

## 2026-09-27: Website v1 (Next.js + scroll-driven 3D hand)

**Goal:** Build the project website on the design system, with a 3D hand that tells the story as you scroll.

**Setup:** Next.js 16 (App Router, Turbopack), TypeScript, Tailwind v4 mapped to the design tokens, React Three Fiber 9 + drei 10, GSAP 3 ScrollTrigger + Lenis, MDX via `@next/mdx`. Built by a lead agent plus Content, 3D, Docs, Pages and Scroll agents, then design/accessibility/performance/code reviews (plan in `website/PLAN.md`).

**Result:**
- 26 static routes: home, project, hardware, software, docs (7 pages with search, table of contents, prev/next), build log (3 posts), gallery (lightbox), contribute, 404, sitemap, robots, OG image. A hand lab at `/dev/hand` has sliders for every animation value.
- Placeholder hand built from primitives with all 17 joints of the planned full hand; the real `hand.glb` swaps in with one line (`src/components/three/model.ts`).
- Lighthouse (production build, local): every route 90+ on mobile and 100 on desktop for performance; 100 for accessibility, best practices and SEO. axe: no serious/critical issues in light or dark.
- The homepage first scored 66 on mobile: parsing three.js (~270 kB gzipped) and building the scene blocked the main thread for ~3.5 s under Lighthouse's CPU throttling. Deferring the environment map / edge geometry and compiling shaders asynchronously didn't help much. What worked: loading the 3D scene on the first interaction (scroll, touch, mouse, key; or after 10 s). Mobile went to 95, TBT 130 ms.
- Design-system changes: `.grid` → `.auto-grid` (clashed with Tailwind's `grid`), mobile menu below 1024px, lighter secondary buttons in dark mode. Code blocks use Shiki's high-contrast GitHub themes (the normal ones failed contrast).

**Conclusion / next:** Replace the placeholders (photos, videos, `hand.glb`, a static hand render for no-JS/reduced motion), choose hosting and a domain (`content/site.json`), add CONTRIBUTING.md and a code of conduct.

---

## 2026-09-27: Pinch points on the index knuckle (MCP flex + sideways), design change, not yet printed

**Goal:** Finish the index so every pass-through tendon crosses every joint on its axis; the owner wants to test the whole finger. The DIP needs nothing (no tendon passes it).

**Setup:** joint-zero STEP, OpenCASCADE prototype and occupancy maps (`research/experiments/2026-09-27-index-pinch/`).

**Result:**
- Key fact: an axis is a line, so several tendons can sit side by side along it and all be "on the axis". For the flex joints (axis across the finger) tendons go side by side; for the sideways joint (axis through the palm) they stack vertically.
- **MCP flex** (proximal segment tongue, x −11.04…−6.03): drum groove for the MCP's own loop at x ≈ −9.5 (tie hole next to it); **one** 1 mm pass-through slot at x −8.03…−7.04 carrying the PIP and DIP loops (4 strands), open to the palm and splitting into two channels further on. Change: same plug as the PIP, with a 1.4 mm hole on the axis (0.8 mm walls to the tongue side and the drum groove). Checks: plug never exposed outside the part (the only "unenclosed" plug edges are inside the existing internal funnel), tendon path clear from −5° to 100°.
- **MCP sideways** (index base): three palm channels (x ≈ −11.9, −8.5, −5.25; one per loop) feed a wide horizontal slot (5.4 × 3.6 mm) at the sideways axis. The side loops crossed it about 2 mm off the axis, so ±15° of sideways movement changed their length by up to 0.73 mm (~5° of joint movement). Change: two 1.2 mm thick blocks leaving a 1 mm vertical slit on the axis; length change through the slit is 0.00 mm. At full ±15° the side strands touch the *existing* slot edge ~5 mm before the joint (unchanged by this).
- Fusion script: `hardware/cad/fusion_scripts/TendraIndexPinch`. **Applied in Fusion (2026-09-27):** both changes report "slot filled: yes, tendon opening clear: yes", checked on the result in component coordinates.

![before/after](experiments/2026-09-27-index-pinch/index_pinch_before_after.png)

- **Re-checked in the live design via the Fusion MCP (2026-09-28):** all joints at 0, all six Tendra features healthy. PIP and MCP holes are clear along their whole length; the tendon channel past the PIP plug angles ~0.07 mm/mm toward the thumb side on its way to the DIP (normal). Sideways slit clear and centred.
- **Added `Tendra ABD slit fillet` (2026-09-28):** 0.4 mm fillet on the 4 vertical slit edges, so the side strands (bent up to ~35°) run over rounded edges instead of sharp corners. The slit is still 1 mm wide in the middle (on the axis), and 0.4 mm of flat remains on each 1.2 mm block. The PIP/MCP hole entrances were left sharp on purpose: rounding them moves the tendon's contact point off the axis. Deburr them by hand after printing.

**Conclusion / next:** Owner saves the design, prints the index base, proximal and middle segments, and tests every joint for coupling.

---

## 2026-09-27: Pinch point on the index PIP axis (design change, not yet printed)

**Goal:** Make the fingertip (DIP) tendon cross the PIP joint exactly on its axis, so its length no longer depends on the PIP angle (owner's choice over idler pulleys).

**Setup:** STEP export, OpenCASCADE prototype (`research/experiments/2026-09-27-pip-pinch/pinch.py`). Owner confirmed: only the DIP loop passes through the PIP. Each joint's own loop wraps a drum on the child segment and is tied through a hole in it.

**Result:**
- PIP drum (the middle segment's own tendon groove): groove bottom radius ≈ 6 mm, so the PIP lever arm is ≈ 6 mm. With the 10 mm spool, that's ≈ 389 half-steps per joint radian (1 : 0.6 of the current 1:1 default), still to be confirmed by calibration.
- The DIP tendon slot in the middle segment is 1 mm wide (next to the drum groove) and open toward the palm from the axis to ~6 mm distal.
- Change: fill that slot from the axis to 6.5 mm distal, leaving a 1.2 mm hole whose entrance is on the axis. The plug's palm side leans back 15°, so the tendon has clearance up to 100° of flexion.
- Checks: plug fully enclosed by the segment walls; tendon path clear from −5° to 100°; tendon length across the PIP constant (16.30 mm) versus up to 4.8 mm shorter at 90° with the open slot. Remaining error from the 0.6 mm hole radius is ≈ 1 mm at 90°.
- Fusion script `hardware/cad/fusion_scripts/TendraPipPinch` applies it. It first checks that the open design matches the STEP geometry, then asks before changing anything.

![before/after](experiments/2026-09-27-pip-pinch/pip_pinch_before_after.png)

- **Applied in Fusion (2026-09-27):** the script's own final check reported "NO", but TendraInspect confirmed the change. The middle segment grew by 28 mm³ (the plug), and a new r = 0.6 mm cylinder runs along the segment at the PIP axis height and at the predicted position across the segment (−7.50 mm, predicted −7.499). The check was wrong because adding features makes Fusion re-solve the joints, and the finger snapped from the STEP export's pose (index ~6° sideways, PIP ~5° bent) back to all joints at 0. The final check now tests the result in the component's own coordinates.
- **Re-exported STEP** (all joints at 0) and re-checked on the real geometry: the hole centre is 0.000 mm from the PIP axis height, the plug is present, and the DIP tendon path is clear from −5° to 100°.
- **Lesson:** export STEP with all joints at 0, and write CAD scripts against the live design geometry, not a posed export.

**Conclusion / next:** Owner prints the middle segment, and tests whether the fingertip still moves when only the PIP moves. Deburr the hole entrance so it doesn't cut the line. If it works, do the same at the MCP (PIP and DIP loops pass through) and on the thumb.

---

## 2026-09-27: Tendon routing review and joint coupling

**Goal:** Understand the tendon drive and find what limits smooth, clean motion.

**Setup:** Owner's description plus the URDF/MJCF. Each joint has one 28BYJ-48 in the forearm driving a closed pull-pull loop (flexor and extensor strands wound in opposite directions on one 10 mm radius spool). Each joint has 2 bearings (one per side) and a hole at the joint; tendons for more distal joints pass through that hole. Tendon: 0.4 mm fishing line.

**Result:**
- **Coupling confirmed by the owner:** moving one joint moves the more distal joints, because tendon path lengths change when the joints they cross move.
- Why a hole at the joint doesn't fully fix it: the path length is constant only if the tendon's contact point is *exactly* on the joint axis. Any offset e (hole beside the pin, hole wider than the tendon so it slides to one edge, strands at different spots) changes the length by ≈ e·θ, and the offset can flip sides with the bend direction. Over a ~95° range, each 1 mm of offset is ~1.7 mm of tendon, which is ~20° of unwanted motion at a joint with a 5 mm moment arm. If the palm-side and back-side strands of one loop have different offsets, loop tension also changes (slack or over-tight).
- **STEP analysis** (`hardware/cad/Hand assebly.step`, read with OpenCASCADE, index finger sliced along and across): joints are forks, with 4 mm axle bosses on the child running in 8 mm bearing seats (4×8 mm, e.g. MR84) in the parent's side lugs. There is no through-axle; the child's knuckle has a central slot, and the tendons run in ~1 × 4 mm channels at about axle height, with funnel-shaped openings at each joint (about ±4 mm toward palm and back). The channels narrow ~13–15 mm on either side of each axis. When a joint bends, the straight line between those narrow points wants to pass far to the palm side (≈10 mm from the axis at 90°, outside the finger), so the tendons press on the palm-side funnel walls. Estimated effect: pass-through strands shorten by ≈ 4 mm × θ (~6 mm at 90°), both strands of a loop in the same direction (slack), plus high friction at the funnel edges. Routing and anchor points are still to be confirmed with the owner.
- The firmware maps joint → motor independently (`kDefaultStepsPerRad` per joint), so it can't compensate.
- Other limits: 28BYJ-48 gearbox backlash (a few degrees at the output, ~0.5 mm of tendon on the spool); low force (~3 N of tendon force at 10 mm spool radius); nylon monofilament stretches and creeps under load.

**Conclusion / next:**
- Mechanical: put a small **idler pulley on each joint axis** (e.g. on the pin between the bearings) and wrap the pass-through strands around it, palm strand on one side, back strand on the other. Then each crossed joint changes the tendon by exactly ±ρ·θ: the loop length stays constant and the coupling becomes linear.
- Software: replace per-joint scaling with a **coupling matrix**, `motor = A · q`, measured per tendon.
- Tendon: consider braided PE (Dyneema) instead of nylon monofilament if it's mono; add a tension adjuster per loop.
- Sim: model the tendons as MuJoCo fixed tendons so the sim shows the same coupling.
- Consider a smaller spool (4–5 mm radius) once the joint moment arms are measured.

---

## 2026-09-27: Website design system v0.2

**Goal:** Define the visual identity of the project website before building real pages.

**Setup:** `website/assets/` (tokens, base, components CSS + `site.js`), reviewed on `website/styleguide/index.html`. Plain CSS + vanilla JS, no build step; site framework still undecided.

**Result:**
- v0.1 was "precision lab at night": dark, signal orange, mono labels, grain, blueprint grid. Owner feedback: **too robotic and nerdy**. They want light, clean, Apple-like, not orange, open to everyone.
- v0.2: light default (white / `#F5F5F7` bands), optional dark mode, one blue accent `#0066CC` for clickable things only, Inter for all text, pill buttons, 22 px rounded cards, soft shadows, plain-language copy.
- Contrast measured in the browser, all WCAG AA or better. Light: text 15.5:1, muted 4.7:1, blue text 5.1:1, button label 5.6:1. Dark: all at least 6.3:1.
- Checked: no horizontal scroll at 390 px, no console errors, reveals and counters show instantly with reduced motion or with JS off.

**Conclusion / next:** Audience matters more than tech flavour; the site should feel approachable. Next: owner reviews, then choose the site stack (e.g. Astro on GitHub Pages) and self-host fonts.

---

## 2026-09-27: Python `tendra` package + digital twin v1

**Goal:** Control the hand from the PC with one API for sim and real, and drive the real hand from the MuJoCo sliders.

**Setup:** `software/tendra` (Hand, SimHand, RealHand, FakeEsp32), `sim/twin.py`, pyserial 3.5.

**Result:**
- 20 tests pass, including consistency checks that Python, `config.h` and the MJCF agree on joint names and limits.
- Twin smoke test with the software ESP32: viewer, simulation, bridge and status run together and shut down cleanly. Targets are sent only when changed, at most 20 Hz.
- At rest the sim thumb sags ~1.2° under gravity (soft position actuator), while a stepper holds rigidly. Tune the actuator kp against the real hand.

**Conclusion / next:** Waiting for the finished hand: first power-on checklist, direction check, then scale calibration per joint (build a guided calibration tool).

---

## 2026-09-26: Firmware v0.1 (steppers)

**Goal:** Smooth, non-blocking control of 8 steppers from the PC, behind a HAL that the SCS0009 servos can later plug into.

**Setup:** PlatformIO, espressif32 / Arduino, `esp32-s3-devkitc-1` board with 16 MB flash, PSRAM off, USB CDC on boot.

**Result:**
- Builds cleanly: RAM 5.9%, flash 4.1%.
- Motion profile (trapezoidal, step-by-step: v² ± 2a per step) tested on the PC: ends exactly on target; a 4000-step move takes 5.506 s (ideal 5.5 s); reverses cleanly mid-move; worst step-to-step acceleration 1761 vs a 1600 steps/s² limit (discretisation).
- Half-step mode for smoothness. Coils are released after 1 s idle to respect the 5 V / 2 A supply. The coil phase is kept continuous across `Z` (re-zeroing), so there's no jump when re-energizing.
- **Not yet tested on hardware**; the hand isn't finished.

**Conclusion / next:** PC-side Python client + digital twin v1 (MuJoCo sliders drive the real hand). On hardware: first power-on checklist in `firmware/README.md`, direction check and scale calibration per joint.

---

## 2026-09-26: First MuJoCo model

**Goal:** Load the thumb + index in MuJoCo with correct physics and joint conventions.

**Setup:** `sim/convert.py` (raw Fusion export → `sim/models/tendra_hand.xml`), MuJoCo 3.14.0, Python 3.12.

**Result:**
- Mass recomputed from meshes at PLA density: **131 g** (the export said 821 g, steel).
- `Indexfix_1.stl` has inconsistent face orientation, so MuJoCo's exact inertia rejects it. Legacy inertia is used for it (it overestimates slightly: 3.9 g vs ~2.5 g expected).
- Joint directions checked with fingertip kinematics. The thumb base rotation in the export was already "opposition = positive"; thumb MCP and CMC flex were flipped.
- Collisions: palm ↔ finger bases overlap because the palm is welded to the world, so MuJoCo's parent-child filter doesn't apply. Palm ↔ thumb metacarpal "collides" at any thumb rotation of 10° or more, which is a convex-hull artifact. Both are excluded. Random-pose sampling shows the remaining contacts (thumb ↔ index) are physically plausible.
- Position actuators (kp 0.5 N·m/rad, ±0.05 N·m) reach targets within 0.8°; the simulation is stable.

**Conclusion / next:** Owner compares the viewer motions with the real hand. Then: firmware skeleton + stepper HAL (Phase 1). Later: convex decomposition of the palm, measured masses, system identification.

---

## 2026-09-26: Project setup and URDF inspection

**Goal:** Understand the Fusion 360 URDF export of the thumb + index prototype and set up the project.

**Setup:** `hardware/robot_description/fusion_export/`, exported with the fusion2urdf plugin.

**Result:**
- 9 links, 8 revolute joints = **8 DOF** (index: MCP abduction, MCP flex, PIP, DIP; thumb: base rotation, CMC flex, MCP, IP).
- Joint limits match the real hand closely (owner-confirmed).
- **Masses are wrong:** every part has a density of about 7850 kg/m³ (steel, Fusion's default material). Total 821 g; about 130 g expected for PLA at 100% infill.
- **Inertias are rounded** to 1e-6 kg·m². `Indexfix_1` and `Indextip_1` get zero principal moments, which is physically invalid.
- Placeholder effort/velocity limits (100). No damping or friction.
- Thumb joints 7 and 8 have opposite axis signs, so flexion is negative on one and positive on the other.
- `Indexfix_1.stl` has 2 open edges (minor).
- Pin review for the ESP32-S3-**N16R8**: GPIO 35–37 belong to the octal PSRAM (usable only with PSRAM disabled), and GPIO 0 is a boot strapping pin on motor 7.

**Conclusion / next:**
- Keep the raw export unedited, and generate a cleaned model with a script (fix mass/inertia, rename joints, flexion-positive).
- Decisions: name **Tendra Hand**; MuJoCo first (no NVIDIA GPU, so no local Isaac Sim); PlatformIO; Python 3.12 via uv; USB CDC serial link.
- Licensing: Apache-2.0 (code), CERN-OHL-S-2.0 (hardware), CC BY 4.0 (docs). NonCommercial and GPL options were considered and rejected. The business edge should come from brand, kits, quality and speed; share-alike on hardware keeps improvements open.
- Next: git + licenses, Python environment, URDF → MJCF converter, joint-slider viewer.

## 2026-12-07: Ratchet spool test print (PLA, no servo yet)

**Setup:** `hardware/cad/forearm/print_spools.py` writes oriented STLs and a Bambu 3MF plate to
`hardware/print/forearm/spool_test/`. It holds 2 hubs (plate down), 3 tensioners (hex down, so the flexure pawls print
in the layer plane) with pawl arms 1.0 / 1.2 / 1.4 mm, and a test stand. The stand is a fake horn (boss + 4 printed
pins + an M2.5 pilot) with a tie block 40 mm away, so a closed strand loop can be tightened by hand. The tensioner
now has an engraved arrow on its hex for the tightening direction (+theta, anticlockwise seen from outside).

**Conclusion / next:** the owner prints in PLA as a fit and click test. Feed the chosen pawl thickness and the fits
(hub on the boss/pins, tensioner on the post) back into `params.py`, then print 16 sets in PETG. Measure a real
HLS3606M horn when the servos arrive.

## 2026-12-09: Hand-pull test of the tendon finger (owner)

**Setup:** tendons pulled by hand. PTFE tubes from the forearm to the finger base; aluminium rods at every sharp edge
and joint, so the line bends over metal, never print. Line: Dyneema 0.15 mm (0.4 mm planned).

**Observations (owner):** the joints swing freely with the tendon unhooked, so the joints and routing are not the problem.
Pulling feels hard because the moment arm (drum r ≈ 6 mm) is small next to the finger (~90 mm): it's leverage, not
friction. Fine control is hardest when gravity works against the finger.

**Analysis:**
- Gravity torque on a ~15 g finger at ~45 mm is ≈ 0.007 N·m, i.e. only ≈ 1.1 N in a 6 mm-drum tendon. An HLS3606M on
  the 6.5 mm spool gives ≈ 90 N stall / 23 N rated (`forearm/params.py`), i.e. ~20× margin at its rated torque, so the
  servo handles gravity easily. By hand it feels hard because 1° of joint = only 0.1 mm of tendon: fingers can't make
  such small pulls on a thin line.
- The fine-control problem against gravity is most likely **slack switching sides** in the antagonistic loop: when the
  load changes direction, the loaded strand swaps, and any slack/stretch shows up as a drop. Thin line makes it worse
  (0.4 mm has ~7× the cross-section of 0.15 mm, so ~7× less stretch).
- ⚠ 0.15 mm Dyneema (~15–20 lb, ≈ 70–90 N break) is at or below the HLS stall strand force (90 N). Swap to 0.4 mm
  (~50–80 lb) before driving it with HLS servos, or cap the torque limit.

**Next:** swap to 0.4 mm line; pretension the loop with the ratchet spool (3–5 N); measure tendon force with a luggage
scale or hanging weights; with servos, add gravity feed-forward and a current-limited grasp.

## 2026-12-11: Research: Hyperhands F1 and its teleop gear

**What:** looked into the Hyperhands F1, a tendon-driven hand launched at GITEX Dubai on 2026-12-09, and the gloves used with it. Full notes: `research/references/hands/hyperhands-f1.md`.

**Findings (manufacturer claims):** 37 DOF, 19 of them active. Forearm actuators pull the finger tendons, and the MCP joints and wrist are driven directly by motors. The joints are rolling and pin-free. 35 N fingertip force (40 N thumb, 60 N pinch). The hand weighs < 300 g (1.3 kg with the forearm). One tendon can be swapped in about 3 min. Joint angles are estimated from tendon length plus a correction model. **No public source names a glove**: the L1 demo used webcam hand tracking, and their data-collection hardware probably comes from partner Lumos Robotics.

**Takeaways:** a direct-drive MCP is a possible V2 answer to our MCP torque gap. 30–40 N is the 2026 flagship fingertip level. Keep pin joints until someone tests rolling joints independently. Quick tendon swap is worth designing for. Webcam tracking is enough for our first teleop data.

## 2026-12-14: text-to-cad installed; printability check of the Palm v2 wrist spacer

**What:** installed the text-to-cad plugin (github.com/earthtojake/text-to-cad, MIT; skills `cad`, `print3d`, `fea`, ...) for Claude Code (user scope) and its `cad` CLI 0.11.25 (`uv tool install cad`, telemetry turned off with `cad telemetry off`). Owner's printer: **Bambu Lab X2D, 0.2 mm nozzle, Bambu PLA Basic** (Bambu Studio presets).

**Check:** `cad step dfm hardware/cad/wrist/out/rigid/wrist_spacer_palm_v2.step --process printing --material pla --nozzle 0.2 --printer "<Bambu Studio project>.3mf"` → **FAILED**: 29 faces with a 0.3 mm wall (minimum 0.4 = two 0.2 mm beads). The ⌀4 holes (r 2, likely the M3 heat-set insert holes) pass 0.3 mm from the flat side face at y = 17.95 (palm-side window/plate region, z −8.6…−2.5). Warnings: 5 flat overhangs, one 10.2 mm bridge, two ⌀14 horizontal holes (crown sags; teardrop or support), 4 knife edges. Best orientation is the current Z-up (least support). The STL check agrees (15 places, 0.30 mm).

**Slicing:** OrcaSlicer is not installed. Bambu Studio's own CLI (`bambu-studio.exe --slice 0 --load-settings ... --load-filaments ...`) runs, but with system presets it **does not fill in the inherited parents**: the G-code said layer 0.2 (asked 0.08), bed 200 × 200 × 100 (defaults), and it stopped with -102 (G-code in the unprintable area of a multi-extruder printer). Don't use headless slices from bare system presets; slice in the Bambu Studio app, or from a project 3MF the owner saved.

**Next:** owner decides on the thin walls (move the insert holes in, shrink the window or thicken the side) in Fusion, then re-run the check.

## 2026-12-15: HLS3606M bench test firmware (3 servos from Feetech)

The owner has 3 × HLS3606M to test (URT board, 5 V supply, ESP32-S3). Spec sheet HLS3606M-C001 A/0: 4.5–7.4 V; at 5 V about 0.11 s/60°, 4.8 kg·cm stall at 1.1 A, idle 20 mA; 1 Mbps and ID 1 by default; 12-bit magnetic encoder (4096 ticks per turn, centre 2048); modes 0 = position, 1 = constant speed, 2 = constant current; address 44 = target torque ("constant force"); overload protection after 2 s above 80 % of stall (address 53 Km); over-voltage cut-off above 11 V or below 4 V; over-heat cut-off above 80 °C.

New env `hls_test` (`firmware/src/hls_test/`) reuses the SCS bus code with the little-endian STS/HLS register map. The firmware safety reviewer found and we fixed: a NaN angle could reach the servo, a negative (multi-turn) position could turn into a huge goal, and the torque default was too high. It now has stall/timeout aborts and only moves mode-0 servos with real angle limits. **To confirm on the bench:** the unit of the torque value (Feetech example: n × 6.5 mA; default 80 ≈ 0.5 A) and of the goal speed (assumed ticks/s). Check by comparing `watch` current and speed against the values you set.

**Bench result (same day):** all 3 servos answer (model 2570, mode 0, 1 Mbps); IDs set to 1, 2, 3. They **ship with angle limits 0..0 = multi-turn mode**; `limits <id> 0 4095` makes them normal position servos (new command). Servo 1 moved 135° → 0° → +45° smoothly, landing within 0.5°. Units: current plateaued at ~500–600 mA with torque value 80, matching **6.5 mA per unit**. Present speed read 20 while turning ~1150 ticks/s, so **speed registers count 50 ticks/s per unit** (the firmware had sent ticks/s, so its speed setting was effectively "max"; fixed). **Problem: the 5 V supply sags** to 4.6–4.7 V at ~0.5 A and dipped to 4.1 V on a direction reversal, tripping the 4.5 V abort. Need a 5–6 V supply of 3 A or more with short, thick leads. Added `vmin` (4.2–5.5 V) for bench runs.

**After the supply fix (same day):** `test 1` passed all six steps (0, ±45, ±90, 0°). The supply held 4.9–5.2 V. Each target was reached within 0.1–0.3°, with no overshoot. While moving unloaded: about 0.4–0.6 A (peak 0.77 A), load 20–29 %, about 100–125 °/s (old firmware, speed effectively uncapped). Holding still: about 80 mA. Temperature 24–25 °C.

**New firmware (speed fix):** `test 1` cruises at **79–92 °/s with 90 °/s set**, which confirms the speed unit of 50 ticks/s. The current while moving dropped to about 0.3–0.5 A (it was 0.4–0.6 A uncapped). Targets were still reached within 0.2–0.4°, at 4.9–5.2 V and 26 °C.

**`test all`:** servos 1 and 2 passed all six steps; servo 3 aborted on one reading of **3.0 V at only 65 mA**. Earlier dips (4.4 V at 377 mA) also didn't follow the load, while the same current otherwise gave 4.9–5.0 V. So the dips point to a **loose contact** (screw terminal, barrel adapter, servo plug), not the 3 A adapter (5.0 V / 3.0 A, XH0500-3000WG). Next: a wiggle test with `watch`. Firmware: the low-voltage abort now needs 3 readings in a row (~30 ms) and warns on each one.

**`test all` passes (all 3 servos, new firmware).** Every move reached its target within 0.1–0.4° at 80–97 °/s (90 °/s set). There was one isolated `WARN 3.6 V` reading at the start of a move (servo 2); the next reading was 5.1 V, so it fits a contact glitch or a measurement spike. Unloaded current while moving: servos 1 and 2 drew ~0.25–0.5 A, servo 3 only ~0.15–0.3 A (less gear friction?). Temperature 25–32 °C.

**Motor board + wheel mode work (owner, 2026-12-15).** New commands: `sweep` (±170° at 360 °/s), `spin` / `turn` (full turns in wheel mode, mode 1 written with EEPROM locked so it is RAM-only, read back before torque on, mode 0 restored after a confirmed torque off), `pose` (each servo its own angle, one sync write) and `fb`; `READY` after every command. A browser board (`firmware/tools/hls_board.html`, Web Serial in Chrome/Edge) drives it: per-motor dials and sliders, live current graphs, a ±720° multi-turn slider with a running turn count, and play modes (teach & play poses, puppet = teleoperation by turning one horn, wave, random dance). Owner: "it's real fun playing around" (board confirmed working; spin/turn on the real servos not reported separately yet). Lesson: on Feetech servos "load" is the drive (PWM) level, high at top speed even when free, so a stall now needs high load **and** almost no speed. Only one program can hold COM3 (board, monitor or upload).
