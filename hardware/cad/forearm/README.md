# Tendra Hand forearm: hand-servo bay (CadQuery, 2026-12-07)

The forearm carries the **16 hand servos** (Feetech **HLS3606M**, sponsored by Feetech) with one ratchet
spool each. (The 2 wrist servos sat here from 2026-12-11; since 2026-12-13 they drive lead screws in two modules at
the top of the transition, right under the wrist: `../wrist/`.) 32 tendon strands leave the spools, turn up over MR63ZZ ball-bearing idlers into their own PTFE
sheaths, and run as one ordered bundle up through the wrist (`../wrist/`) into the palm (`../palm/`). The bay is
ventilated like a chimney, with a mount for a 40 mm fan. Everything is
code CAD: every size is a named number in [`params.py`](params.py) (servo, spool, layout) or at the top of
[`forearm.py`](forearm.py) (printed structure).

```
uv run --no-project --python 3.12 --with cadquery python hardware/cad/forearm/parts.py     # servo + spool parts (~1 min)
uv run --no-project --python 3.12 --with numpy python hardware/cad/forearm/layout.py       # lanes, assignment, fan check
uv run --no-project --python 3.12 --with numpy python hardware/cad/forearm/layout.py --search   # redo the assignment search (~10 min)
uv run --no-project --python 3.12 --with cadquery python hardware/cad/forearm/forearm.py   # the bay + transition (~1 min)
uv run --no-project --python 3.12 --with trimesh --with manifold3d --with numpy --with scipy python hardware/cad/forearm/check_bay.py   # collisions (~10 min)
```

Outputs (V1 world frame, like the palm and the wrist): `out/parts/` (servo model and spool parts in the servo
frame), `out/bay/` (one STEP + STL per printed part, `summary.json`; the assembly `forearm_bay.step` and the
display meshes of bought parts, strands and sheaths are rebuilt and git-ignored).

## Main numbers

| | Value | Why |
|---|---|---|
| Servos | 16 × HLS3606M | owner, 2026-12-07; stall 0.588 N·m, rated 0.147 N·m. The wrist's 2 (17/18) left the bay on 2026-12-13 (lead-screw wrist) |
| Spool radius | **5 mm** (strand centre; 6.5 until 2026-12-10) | owner: the newest spool design, more pull; same ratio as V1's 5 mm spool in the router/sim. Strand force **118 N at stall, 29 N rated** |
| Torque cap | **~75 % of stall** with 0.4 mm line | keeps the knotted line at safety factor 2 (`uv run python -m tendra.tendon`) |
| Bay section | **77.9 × 86.2 mm** (+8 on 2026-12-15: the two columns 4 mm further apart each, for the servo cables; before: 77.9 × 78.2; owner accepted 74.7 × 77.2, 2026-12-07; +0.8 for the hat, +2.4 for the tip bearings; +1.0 on 2026-12-14: sheath rows 0.5 further out so the idler dowels clear the ratchet cups) | one case length + two spools wide; two columns deep |
| Bay height | 121 mm (incl. both plates; 117 with the 2 mm rods, 130 while the wrist servos were in it) | 4 levels per side, left and right interleaved every 12.5 mm |
| Forearm length | wrist centre → bottom plate **251 mm** (280 → 260 → 247 on 2026-12-13: wrist 20 mm shorter, then the wrist servos out of the bay; +4 on 2026-12-14 for the idlers) | human ~260; fan 62 + transition + bay 121 + forearm top (to z −68) |
| Sheath fan | 62 mm tall (was 80): R 20 arc low, straight, R ≈ 40 arc high; ≤ 51.5° tilt; 32 sheaths | same total wrap (friction) as the old 80 mm S; the gentle top stays inside the wrist's funnel |
| Ratchet | 30 teeth × 3 staggered pawls = 4° steps = 0.35 mm of strand | fine re-tensioning |
| Turning idlers | 32 × MR63ZZ (3 × 6 × 2.5) on 3 × 6 mm steel dowels, 90° wrap | owner, 2026-12-14: the same bearing as the thumb's `cmc_rot` idlers; ~2 % loss (the 2 mm rods of 2026-12-10…14 lost ~27 %) |
| Ventilation | intake ~620 mm² (bottom grille), exhaust ~3800 mm² (high; side covers 1143 around the bearing bosses), 155 mm chimney | passive for idle/light use, 40 mm fan for long hard grips (see below) |

## How it works (for a learner)

**Two interleaved columns.** The 16 servos stand in two columns (A at +Y, B at −Y), 4 levels × 2 sides each.
A left servo has its shaft pointing to −X (spool on the little-finger side), a right servo to +X (thumb side).
Left and right alternate every 12.5 mm in height, so their 12 mm wide cases slide past each other: the bay is
only one case length wide plus the two spool stacks. The spools of the two columns sit 2 mm apart in the
middle; the cases point outward. All spools face out under the side covers: take a cover off and every
tensioner is in reach.

**One spool unit, every part as its own file:** `out/spool_unit/` (run `spool_unit.py`): servo, horn, horn screw,
4 pins, hub, tensioner, lock screw, tip bearing, each as STEP + STL in the servo frame (they drop onto the servo
where they go), numbered in assembly order, plus `spool_unit.step` with all of them. Print `5_hub` and
`6_tensioner`; the rest is bought.

**The spool (after the ORCA hand's tensioner; newest version 2026-12-10).** Each servo carries:
1. its stock horn, with 4 steel M2 set screws in 4 of its 8 holes standing up as **drive pins**;
2. the **hub** (printed), keyed on those pins: it holds the first strand groove (r 5) and a **ratchet cup** with
   30 saw teeth inside;
3. the **tensioner** (printed): it turns on the hub's post, holds the second strand groove, and has 3 spiral
   **flexure pawls** that click into the cup's teeth (each pawl offset by 1/3 tooth, so there is a click every 4°).
   On top of its 12 mm hex sits a **hat** (Ø 8, 4.3 tall) that goes over the top of the post;
4. the horn is held on the servo shaft by **Feetech's own screw** (M2.3 × 5, under the hub, which has a pocket
   for its head), and one **M2 × 8 self-tapping** goes through the hat's roof into the post top (owner 2026-12-14;
   before, one long M2.3 × 20 went through everything into the shaft). No washer: the hat's roof rests on the post
   top, and the screw head sinks into the hat. Screw snug = the tensioner is locked by friction; a quarter turn
   looser = it can be ratcheted. The hub stays on its 4 pins; the side cover's tip bearing keeps it from lifting
   (0.5 mm at most, the pins reach 3 mm into it);
5. the **tip bearing** (owner, 2026-12-11): an MR128ZZ (8 × 12 × 3.5) pressed into a boss on the inside of the
   side cover. When the cover goes on, each bearing slides over its hat, so the spool is held at **both ends**
   (servo shaft + cover) instead of hanging off the servo shaft. Without it, the extensor's pull 14.3 mm out bends
   the HLS output shaft with up to 1.7 N·m at full stall; now the tip bearing takes ~74 % of the extensor's
   pull (~43 % of the flexor's) and the shaft barely bends. The strands pull across the shaft, so the load
   lies in the cover's own plane, where a 2 mm plate is stiff. The hats locate the cover; 6 × M2 × 8 self-tapping clamp it.
Both strands are tied in **anchor tunnels** that run 0.9 mm under the groove floor (the first test print's
tunnels ran at the surface and their skin broke). To re-tension: take the side cover off (the bearings stay in
it), loosen the screw a quarter turn (the hub stays on its pins), turn the hex the way of the arrow on the hat with a 12 mm socket (it goes over the hat and the
screw head) or spanner, and tighten the screw again. The pawls stop it from turning back. So each joint's tendon
loop is tightened in 0.35 mm steps without taking the spool apart. The ratchet stays as big as before (Ø 21, 30
teeth) although the groove shrank: at stall the HLS puts ~68 N on one pawl tip. The servo turns hub and
tensioner together; one strand winds on while the other winds off (an antagonistic pair).

**One part fits all 16 slots.** Half the slots are mirror images of the others (left vs. right, column A vs.
B). A ratchet only works one way round, so in the mirrored slots the hub strand leaves the spool at the
**bottom** instead of the top: mirror + upside down = a plain rotation, and the strand pulls every tensioner the
same way. Which of a joint's two strands (flexor or extensor) sits on the hub doesn't matter to the ratchet:
the firmware calibrates each joint's direction anyway.

**Strands never touch.** Each strand runs straight from its spool toward its column's front (+Y for A, −Y
for B), turns 90° up over an **MR63ZZ idler** (a small ball bearing, 3 × 6 × 2.5, on a 3 mm steel dowel pressed
into the ladder walls on both sides of its 3.1 mm lane slot) and enters its sheath right above it. The sheath sits on a 1.5 mm shoulder in a **stop
shelf** (Ø1.1 strand hole below, Ø2.0 seat above, **6 mm deep** since 2026-12-11 so the tube is held firmly; the two
highest shelves meet the lane plate and hold 2 mm). On top, every tube is guided **6 mm** too: the 3 mm lane plate
plus a 3 mm pad over each group of 4 holes (snug Ø2.1, each hole along its own tube's path). Every strand has its own lane: an x column (one slot per groove)
and a y row (lower levels further out, so lower sheaths pass outside the upper idlers). The dowel holes go through
all three walls of a ladder, so every dowel is pushed in from outside (side cover off) through its idler with a
3 mm pin punch (hold the idler in its slot with tweezers). Every dowel hole in the inner and outer walls is a closed
ring (2026-12-15: those walls keep r 9.5 from the spool axis, `SPOOL_CUT_R_SIDE`, since they only face the r 8.5
flanges; before, the cup's r 11.5 cut opened the 4 top-level holes by 0.54 mm). Only the middle wall, where the
ratchet cup (r 10.5) turns, keeps an 11.5 cut, so the 4 top idlers' middle holes stay a C (2.3 mm open, still holds
the 3 mm dowel).

*Idler vs. rod (trade-off, owner 2026-12-14):* from 2026-12-10 to 12-14 the strands slid over fixed 2 mm aluminium
rods: simpler and 4 mm shorter, but ~27 % of the pull was lost to friction (μ ≈ 0.15), with hysteresis and wear.
The idler rolls: ~2 % loss, no wear on the strand, and it is the same MR63ZZ as the thumb's `cmc_rot` idlers (one
part to buy). At stall an idler carries √2 × 118 = 166 N, just under the MR63ZZ's static rating (~180 N; at the
75 % torque cap ~125 N); its 3 mm steel dowel bends at ~64 MPa, far below steel's yield.

**Ventilation (2026-12-10).** 16 servos in a closed box get warm: idle ≈ 2–3 W in total, a long hard grip
10–30 W (HLS3606M rated 0.35 A at 6 V ≈ 2 W per servo, all heat while it holds). The bay is a **chimney**: cool
air comes in through the **grille in the bottom plate**, spreads in the ~5 mm plenum under the lowest servos,
rises past the cases, horns and spools, and leaves high up through slots in **both side covers** (top 30 %),
**both front walls**, and the **lane plate** into the transition, whose **side walls** are slotted too. There
are no vents low on the sides on purpose: a fan pushing in at the bottom then has to drive its air through the
whole bay instead of straight back out. Slots are 2 mm wide (fingers and screws stay out). The transition's side walls carry 3
slots on each side of each wrist-module opening (|y| 17.5 / 23 / 28.5, pitch 5.5; 45 / 35 / 13 mm long, the
outer ones shorter because the shell narrows toward the top; 2026-12-14).
- **Now (passive):** the inlet (~620 mm²) limits it: ~3 W carried away at a 15 K rise by the chimney alone, plus
  what the shell itself loses. Fine for idle and normal use.
- **Later (fan):** a **40 × 40 × 10 mm 5 V fan** (e.g. Noctua NF-A4x10 5V) screws under the bottom plate with
  4 × M3 × 16 socket head screws from the M3 kit (32 mm pitch, pilots in the plate; they poke 2 mm into the plenum) and blows in; its cable goes through
  the 4 × 3 slot beside it. ~2 L/s through the bay takes 30 W away at a ~12 K rise. The spine screw under the
  fan hub is counterbored so the fan sits flat. Idea for the firmware: the HLS reports its temperature over the
  bus, so the ESP32 can switch the fan (MOSFET) when any servo gets warm. Leave the grille open when the arm
  (elbow) is attached later.

**The fan is a ribbon.** Above the bay, the 32 hand sheaths must squeeze from ~72 × 75 mm into the wrist comb (9 × 4
grid, pitch 2.6). The fan splits into a front and a back half; the wrist servos lie across the forearm in the gap between them (≥ 1.2 mm from every sheath). `layout.py` gives every sheath **the same S-profile** (since 2026-12-11: an R 20 arc just above the lane plate, a straight
piece at 51.5°, then a gentle R ≈ 45 arc up to the comb; the old two R 51 arcs needed 80 mm, this needs 62 with the
same total bend, so the same friction), scaled to its own sideways move, so at
every height each sheath has done the same share of its move. Then two sheaths can only meet if their straight
plan-view paths do, and the joint ↔ slot assignment is chosen (full search, 8! orders × 2⁸ flips per column) to
keep those paths apart (the two columns' best candidates are paired): no sheath crosses another; the closest pair (ring/middle, column B) passes at 1.50 mm
centre to centre, so those 2 mm tubes press ~0.5 mm into each other at one height and flex aside (with the old 6 × 6
comb it was 1.84; each column alone still reaches 1.84, but no such order of column B clears column A). The strand inside its own tube never touches another strand.

## Parts

Printed (PETG or PA-CF; screws are self-tapping into the print unless noted):

| Part | What | Fixings |
|---|---|---|
| `spine` | bar between the two columns: all inner servo tabs | 32 × M2 × 8 (tabs); the plate screws go into its ends |
| `beam_A`, `beam_B` | per column: the outer tab beam (separate part since 2026-12-15) | 32 × M2 × 8 (tabs); 3 × M2 × 8 each from outside through the front wall; the plate screws go into its ends |
| `frame_A`, `frame_B` | per column: two idler ladders (slots, dowel holes, stop shelves), front wall with exhaust slots and a guide channel for the beam (2 rails, 0.2 clearance per side, chamfered lead-in) | the beam's 3 screws pass through it; the plate and cover screws go into its ends |
| `plate_bottom` | closes the bay at the bottom: intake grille, 40 mm fan mount, fan cable slot (4 mm thick) | 7 × M2 × 8 self-tapping (the centre one counterbored) |
| `transition` | lane plate (floor, one hole per sheath, exhaust slots) + slotted shell around the fan + flange to the wrist; open at both sides for the wrist's actuator modules (their outer walls close it), a post on the lane plate for the wrist servos' inner tabs | 7 × M2 × 8 self-tapping down into the frames, 4 × M3 up into the wrist's inserts, 4 × M2 × 8 (wrist servo tabs) |
| `transition_cover` | closes the front window used to reach those screws | fixing not modelled yet |
| `cover_L`, `cover_R` | spool access covers with exhaust slots at the top, 8 bearing bosses each (the spools' tip support) | 6 × M2 × 8 self-tapping each, into the front walls' ends; MR128ZZ pressed in |

Bought: 16 × HLS3606M, 64 × M2 × 5 set screws, 16 × M2 × 8 spool lock screws (the horns keep Feetech's screws),
32 × MR63ZZ + 32 × 3 × 6 mm steel dowels, 16 × MR128ZZ, PTFE tube 1 × 2 mm, 100 × M2 × 8 self-tapping (every screw in the bay: tabs, beams, plates, covers; the plates and
covers were M2.5 until 2026-12-14: an M3 pilot would leave only 0.25 mm of wall there). Later: a 40 × 40 × 10 mm
5 V fan + 4 × M3 × 16 socket head screws.

**Assembly order** (2026-12-15): build the **servo block on the table**: the 16 servos onto the spine and the two
tab beams (every tab screw is in the open; before 2026-12-15 the beams were part of the frames, and the ladders
blocked all 32 outer tab screws). Lay the cables into their layers. Slide each frame on from its front (checked: it
clears the servos, spine and cables all the way); the beam drops into the channel between the frame's two guide
rails, which lines up the 3 screw holes; 3 screws through the front wall into the beam. Then
the 32 idlers and their dowels (from outside, a drop of retaining compound if a dowel is loose), horns, pins, hub, tensioner, screw; then strands; the bottom
plate (and the fan); the transition (its screws from inside, through the front window), the transition cover and
the side covers.

## Servo cables (2026-12-15)

Measured by the owner: the cable leaves a **rubber grommet on the shaft end** of the case (the short end, which points
to the middle of the bay), 6 wide, 4 tall, sticking out 4, its lower edge 5 mm above the case bottom (now part of the
servo model, `parts.grommet()`). Then a flat 3-wire cable **5 × 2 mm, 150 mm long**, and a plug into an
**SCS-Y4-2012** bus splitter (3 ports: in, servo, out; ~25 × 25 × 10). Two lines of 8 servos = 14 splitters.

- The two columns sit **4 mm further apart each** (`SHAFT_Y` 11.5 → 15.5): between them is a **cable slab**,
  |y| < 5 (the spools' cups start at |y| 5.0). The sheath fan above keeps its height and angle (largest move
  41.7 → 44.8 mm, smallest gap still 1.50, bends ≥ R 18.8).
- The **spine** is now a core (|x| ≤ 3.25, 1.5 mm from the grommets since 2026-12-16; was 4.25) the whole height plus one pad under each inner tab; beside the core,
  between the pads, the grommets have room.
- Each cable turns from its grommet into one of **two layers** (|y| 1.4 / 3.7 centres: levels 0 and 2 inner, 1 and
  3 outer), runs out and down, and leaves through a **notch at the bottom of each side cover** (owner 2026-12-15:
  the electronics sit outside the forearm for now). The notch is 11 wide (a plug passes) and 13.5 tall, open at the
  cover's bottom edge; the bottom plate closes it. Levels 0–1 run out low (3.5 mm above the plate), 2–3 above them
  (10 mm), so no two cables in a layer cross. `forearm.cable_routes()` / `cables()`; `check_bay.py` checks them.
- Cable left **outside the side cover**: 44 mm for the top servos (AR3, BR3) up to 109 mm (AL0, BL0)
  (`summary.json` → `cables_spare_outside`). The splitters go right beside the forearm, or use a bus cable as an
  extension for the top servos.
- Power (see `research/log.md` 2026-12-15): the URT-2 carries only signal + GND (V pin of its plug removed); 5 V goes
  into the **middle** splitter of each line, each line with its own 5 A fuse.

## Control box under the forearm (2026-12-15, `ebox.py`; parked)

**Parked (owner 2026-12-15):** the electronics go outside the forearm first; the box comes later. `ebox.py` still
assumes the cables come down through the bottom plate and that the plate has 4 lugs; both are gone now, so update
it before printing it.

A box that hangs under the bottom plate (same 77.9 × 86.2 outline, **73.5 mm deep**; forearm with the box ~325 mm
from the wrist centre). It holds the servo bus: **14 SCS-Y4-2012 splitters** (2 lines of 8 servos, 7 per line), the
**URT-2** and the **ESP32-S3**. Without it the bay works as before.

```
uv run --no-project --python 3.12 --with cadquery --with numpy python hardware/cad/forearm/ebox.py   # box + trays, overlap check
```

| Level (from the plate down) | What |
|---|---|
| cable deck, 7 mm | the servo cables come down the plate's two slots, turn and run to their splitters |
| level 1 | 6 splitters (2 columns × 3 rows; servo socket toward −y) |
| level 2 | 6 splitters |
| level 3 | 2 splitters + the URT-2 (4 M3 bosses) |
| floor | the ESP32 on a bed (slots for its pin rows, USB-C through the −x wall) and the **40 mm fan**, moved here from the plate: it blows in through a grille in the floor, up through the trays and the plate's grille into the bay; 4 × M3 × 16 from below, nuts on top. 5 V cable in through a Ø7 hole in the +x wall; the two 5 A inline fuses lie beside the fan |

- Prints: `box` (upside down, floor on the bed), `tray_1`, `tray_2`, `tray_3` (`out/ebox/`). The trays are open
  frames: each splitter sits on 4 corner pads (solder joints underneath; a dab of hot glue holds it), with a slot
  behind its servo plug and channels along both x walls for the cables. Each tray stands on the one below on 4
  corner legs; the plate's 4 corner lugs press the top one down.
- Fastening: 4 × M2 × 8 self-tapping through the x walls into the plate's lugs.
- Wiring: URT-2 → first splitter of each line (S + G only, V pin out of the plug); 5 V → C+/C− of each line's
  middle splitter through its fuse.
- (verify) Splitter 17 × 20 × 8 from a photo, URT-2 55.8 × 36.6 × 11.5 and hole pattern 48.8 × 28.8 from seller
  pages, the ESP32's pin rows at ±11 mm. The owner measured the ESP32 (65 × 28 × 14) and a plug (~10 × 10 × 5).

## Open points (verify / next)

- Measure servo temperatures in a long grip with the covers on (HLS temperature readback): passive enough, or fan?
- From the drawing, not measured: HLS horn seat height, tab hole spacing across the width (±3.25), boss Ø8, cable
  exit; the stock horn screw's head height (pocket 1.6). Measure a servo before printing the spine and frames.
- `transition_cover` fixing, ribs/lightening on the frames, the industrial-design skin (the owner accepted the
  75 × 77 section on 2026-12-07; a flatter 95 × 55 layout with spools on the top/bottom faces was not pursued).
- The elbow end (the bottom plate) is where the arm (OpenArm) attaches later.
- Fan sheath pairs at 1.50 mm (ring/middle): check on the print that they slide; if not, a 2.8 mm comb pitch or
  slimmer 0.8 × 1.6 tubes in the fan would clear them.
