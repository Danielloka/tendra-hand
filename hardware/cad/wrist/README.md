# Tendra Hand wrist (CadQuery, 2026-12-03; lead-screw rod drive 2026-12-13)

A 2-DOF wrist for the new palm (`hardware/cad/palm/`): **flexion ±50°** (hard stops ±52°) and **deviation −30…+20°**
(stops −32/+22°). Since 2026-12-13 (owner: "slim like 1X") it is driven by **two push-pull rods**, one at each front
corner of the palm, from two **lead-screw actuators** inside the forearm right under the joint (servos 17 and 18,
HLS3606M). From outside only the forearm and the palm are visible; the joint itself is a slim hollow cardan. All 32
tendon sheaths pass through its middle as a flat 9 × 4 bundle. Everything is code CAD: every size is a named number
in [`wrist_params.py`](wrist_params.py).

```
uv run --no-project --with cadquery --with numpy --with shapely python hardware/cad/wrist/wrist.py   # ~7 min
uv run --no-project --with cadquery --with numpy --with shapely python hardware/cad/wrist/wrist.py --quick
uv run --no-project --with numpy python hardware/cad/wrist/kinematics.py              # numbers only (seconds)
uv run pytest hardware/cad/tests/test_wrist.py
```

Outputs in `out/` (V1 world frame, like the palm): one STEP + STL per printed part, `wrist_assembly.step` (all parts
incl. bought parts and the sheaths as simple solids, git-ignored) and `wrist_summary.json` (all numbers and check
results). The palm's interface numbers (wrist centre, base face, 4 × M3, bundle window, clamp top, cell pitch) are
read from `hardware/cad/palm/params.py`, never copied.

## History

- 2026-12-03: geared wrist (2 servos + 17:1 spur gears in an 80 × 87 mm forearm top).
- 2026-12-11: cable drive (the servos moved into the hand-servo bay, 4 strands with a 2:1 tackle round pulleys at the
  palm corners, crossings under the stops, fixed dead ends). Saved as git tag `wrist-tray-deck-v1`.
- **2026-12-13 (owner):** "almost every other hand's wrist doesn't seem visible, 1X's is super slim; the fingers
  have max 12 N, so the wrist needn't be huge." Chosen: **lead screws** (option A), placed in the **corners under the
  wrist**. The four strands, eight pulleys, the forearm top's tray, deck and rails are gone; each servo now drives a
  short screw directly, and a rod pushes or pulls the palm.

## How it works (for a learner)

- **Cardan (universal joint):** a ring sits between palm and forearm. The forearm holds it on two pins along Y
  (**deviation**, side to side); the ring holds the palm on two pins along X (**flexion**, toward the palm). Each
  pin is an M4 set screw in the ring that runs in an MR84ZZ bearing in the lug. Both axes cross at one point, the
  wrist centre. The ring is hollow, so the tube bundle passes straight through the middle.
- **Lead screw:** a coarse thread (T8, **lead 8 mm**: one turn moves the nut 8 mm). The servo turns the screw, a
  brass nut rides up and down on it, and a printed carriage on the nut carries the rod's lower end. A screw turns a
  small torque into a big force: 0.147 N·m (the HLS's rated torque) gives **64 N** on the nut, 0.35 N·m (60 % torque
  limit) **153 N** (efficiency 0.55). Lead 8 keeps it fast (14.8 mm/s at 111 rpm).
- **Two rods, two corners:** each rod runs from its carriage up to the palm's front corner (x ±31.5, 14 mm in front
  of the flex axis). Both nuts up together → the palm tips back (extension); both down → flexion; one up and one
  down → deviation. So both servos always share every motion, and the 2 × 2 map is checked to never fold over
  (`test_both_motions_stay_controllable`).
- **Joints at the rod ends:** top: a **U-joint** (two crossing pins: an M3 screw along the palm's X through a printed
  cross block, and a 2 mm aluminium pin across it into the rod head). It must turn −68…+40° and −44…+34°, more
  than a ball link can. Bottom: an **M3 RC ball link** on the carriage (only 5–17° of tilt).
- **Rod length** (43.5 mm, pin 2 → ball centre) is set by turning the M3 threaded rod in the head: that also trims
  the straight pose.
- **Why x ±31.5:** with deviation the palm swings sideways over the ball, so the rod leans inward by up to 44° and
  at full extension passes under the flex lug's bearing boss. Further out the rod head stays ≥ 1.0 mm clear of it at
  every pose up to the hard stops (at x 27 it hit by 3.5 mm). The price is a weaker flex lever at the far corners
  of the hard-stop rectangle (below).
- **No envelope needed:** unlike the cable wrist, nothing collides anywhere in the hard-stop rectangle, so the
  firmware only has to respect the stops.
- **Angle at power-up (no sensors for now):** the screw turns about 6 turns over the range, and the HLS keeps only
  its single-turn angle at power-off. So home the wrist straight (q = 0) and set both multi-turn counts there.

## Layout

```
   palm (lug, ear, spacer boss) ── U-joint ── rod ──┐            front (-y)
                                                    ball link ── carriage ── nut ── T8 screw (82 mm)
                                                                  MR128ZZ in the bearing plate (axial push)
                                                                  coupler on the HLS horn (torque only)
                                                                  HLS3606M lying across the forearm, case inward
```

- Each **actuator module** (`module_R` / `module_L`, mirror images) is one print: the forearm's outer side wall there
  (x 37…39.4), a back wall and a front strip that guide the carriage, the bearing plate (MR128ZZ from the top) and a
  shelf for the servo's outer tab. The modules stand on the bay's lane plate (z −130) and reach up to z −13. They
  screw into the forearm top's back columns (2 × M3 each) and down into the lane plate (2 × M3).
- The **servos** lie across the forearm in the fan's split gap (shaft up at x ±25.5, top at z −102), right above the
  lane plate. The hand's sheath fan passes them at ≥ 1.2 mm (checked against the forearm layout). Their inner tabs
  screw to a post on the lane plate (`tab_post` in `../forearm/forearm.py`).
- The **forearm top** (`forearm_top`) is now just the comb plate (z −68…−64, the bay interface), a front and a back
  wall and two pads for the dev lugs; it is open at the sides for the modules and the rods.

## Key numbers

| | |
|---|---|
| Joint section | palm lugs x ±24.4 (U-joint screw heads ±36.9), dev lugs y ±23.6; forearm 78.8 × 49.4 at the wrist (the bay width) |
| Rod | U-joint at (±31.5, −14, 0) palm frame; ball at (±25.5, −18.5); 43.5 mm; ball z −71.8…−20.2 over the hard stops |
| Nut force | 64 N continuous (HLS rated) / 153 N at the 60 % torque limit |
| Flex torque, everyday range (±30° / −15…+10°) | ≥ 1.23 / 2.96 N·m (target 1.0 / 2.5) |
| Dev torque, everyday range | ≥ 3.73 / 8.96 N·m |
| Worst pose up to the hard stops | flex 0.37 N·m continuous (~1.4 peak) at the far corners; dev ≥ 2.97 |
| Speed (no load) | flex ≥ 60°/s, dev ≥ 25°/s (everyday range) |
| Screw travel | ~6 turns over the whole range (HLS multi-turn window ±7) |
| Rod clearance | ≥ 1.0 mm to the flex lug; ≥ 10.5 mm to the sheath bundle |

Continuous = the HLS rated torque (0.147 N·m, Feetech's life-test load); peak = the firmware torque limit
(`SERVO_TORQUE_LIMIT` 0.6 of stall on servos 17/18). The fingers pull ≤ 12 N each, so even a full-hand grip a hand
length (~0.1 m) out is a few N·m at most, and the wrist does not have to hold it at the far corners.

## Parts (BOM)

Printed (all in `out/`, PA-CF or PETG): `wrist_ring`, `palm_flange` (clamp pocket + bridges + both flex lugs with
the U-joint spacer bosses), `clamp_plate_1…4` + `clamp_lid` (laminated sheath clamp), `dev_lug_B` / `dev_lug_F`,
`forearm_top`, `module_R`, `module_L`, 2 × `carriage`, 2 × `coupler`, 2 × `collar`, `u_block_R`, `u_block_L`,
2 × `rod_head`.

Bought:

| Qty | Part | Where |
|---|---|---|
| 2 | T8 lead screw, **lead 8** (4-start), 82 mm | one per module |
| 2 | T8 brass flange nut (for lead 8) | on the carriages, 2 × M3 into inserts |
| 2 | MR128ZZ bearing 8 × 12 × 3.5 | bearing plates (the spools' tip bearing: already in the hand) |
| 4 | MR84ZZ bearing 4 × 8 × 3 | cardan |
| 2 | M3 RC ball link (4.8 mm ball) | carriage front (stud into an M3 insert) |
| 2 | M3 threaded rod, ~44 mm | rods (head thread ↔ ball-link cup) |
| 2 | M3 × 12 socket head | U-joint pin 1 (thread-formed through the spacer boss into the lug) |
| 2 + 4 | 2 mm aluminium pin | U-joint pin 2 (cut to 9) + 4 stop pins (cut to 6) |
| 4 | M4 × 8 set screw | cardan axles, in M4 inserts in the ring |
| 6 | M3 set screw × 4 | 2 per coupler, 1 per collar |
| 8 | M2 screw (horn) | coupler pins: stand up out of the horn into slip holes |
| 4 + 4 | M2 × 8 self-tapping | servo tabs: outer on the module shelf, inner on the lane-plate post |
| 4 + 4 + 4 | M3 × 8 (palm), M3 × 10 (dev lugs), M3 × 8 (modules → forearm top, lane plate) | |
| 4 + ~16 | M4 heat-set insert (ring), M3 heat-set inserts | palm flange, dev lugs, forearm top, carriages |

Use medium threadlocker on every set screw.

## Assembly order

1. **Cardan.** Press the MR84s into the lugs, the 2 mm stop pins into the ring, inserts into the ring. Bolt the dev
   lugs onto the forearm top's pads, ring between them, flange over the ring; drive each M4 × 8 set screw through
   the lug's key hole and bearing into the ring's insert until flush. It must move freely up to ±52 / −32 / +22.
2. **Modules.** Screw the coupler onto the horn (the 4 M2 screws stand up as pins), slide the screw into the coupler
   and lock it with the 2 set screws; servo onto the module's shelf (outer tab), MR128ZZ into the plate from the top,
   screw up through it, collar on top (set screw). Thread the nut + carriage on from the top, ball stud into the
   carriage's front insert.
3. **Into the forearm.** Each module stands on the lane plate (2 × M3 down) with the servo's inner tab on the post
   (2 × M2), then the forearm top over the bay: 4 × M3 up into its inserts, 2 × M3 per module into its back column.
4. **Rods.** Turn the M3 rod into the head and the ball-link cup; press the cup onto the ball. Block onto the head
   with the 2 mm pin (pressed into the head, turning in the block); M3 × 12 through the block into the spacer boss.
5. **Set the length.** With both servos at their home count, turn each rod until the wrist sits straight.
6. **Palm** on the lug tops (4 × M3 × 8, ball-end key from the open back).
7. **Calibrate:** torque limit 60 % on servos 17/18, multi-turn mode; hold the wrist straight (flex 0 / dev 0) and
   store both counts. Home the same way at every power-up.

## Checks (all in code)

- `pytest hardware/cad/tests/test_wrist.py` (numpy, seconds): interface numbers equal the palm's; servo numbers from
  `forearm/params.py`; torque targets in the everyday range and the floor up to the stops; no control singularity;
  ball travel fits the carriage range; nut and bearing loads; speed; U-joint and ball-link angles; rods ≥ 3 mm from
  the bundle; bundle bend radius and ring; the clamp pocket swings inside the ring; rotation order.
- `wrist.py` (CAD): all parts valid; interference of every part (rods, U-joints, carriages, nuts, modules, servos,
  the drive stack, the palm chassis STEP) against every other part at the 15-pose rectangle grid up to the hard
  stops; hard stops (2° inside: no touch, 2° past: hit); fan gaps of the right drive's parts to the hand's sheath
  fan; a sanity test that a forced overlap is reported.
- `../tests/test_forearm_layout.py::test_fan_leaves_room_for_the_wrist_servos`: every hand sheath ≥ 1 mm from both
  servo cases and tabs.

## Interface notes

- Palm: 4 × M3 into inserts in the flange's lug tops at (±23.4, ±8) from W (`palm/params.py` `FLANGE_BOLTS`); the
  palm keeps out of the ring and dev lugs (`HEEL_ZONES`).
- Bay (`../forearm/`): the comb plate bottom at z −68 (W frame; comb −64) is the interface: comb holes,
  `INTERFACE_OPEN`, 4 × M3 inserts at `INTERFACE_BOLTS`. The transition is open at the sides (`MODULE_CUT`) for the
  modules, whose outer walls close it there; the servos' inner tabs screw to its `tab_post`.

## Wrist link for the V3 forearm and the current palm (2026-12-26; use this one)

`wrist_link.py`: one hollow part that bolts the owner's V3 transition (Fusion "Tendra Forearm") to their palm (Fusion
"Palm and Fingers"), at the real wrist's distance: **83.0 mm** from transition to palm base. The tubes run in the same
9 x 4 grid on the same axis, so they keep the length they need with the real wrist held straight.

- Bottom: flush with the transition's top (78.8 x 49.4), 4 inserts at (±9.5, ±19.5). Top: flush with the palm's base
  (58 x 26), 4 × Ø2.8 holes at (±19, −7.5 / +7), tube window 18.8 x 15.8 with a funnel under it.
- Palm: 4 x M3 x 12 from inside the palm straight into the plastic (owner: no inserts; 8 mm of thread).
  Transition: 4 x M3 x 5.7 heat-set inserts (hole Ø4, 7 deep) + 4 x M3 x 8 (x 10 also fits).
- Order: link onto the transition from below **before** the transition goes on the forearm; then tubes; then the palm.
- The palm's own file has its base 20.02 mm lower than the old palm's; the link carries it 20.02 mm above that. The
  **real wrist's flange has its palm bolts at (±23.4, ±8)**, so it does not fit this palm yet.
- Checks: `out/link/summary.json` (against the Fusion exports in `ref/`; export again if either part changes).
- Print: `hardware/print/forearm/wrist_link/`.

## Testing without the wrist: rigid spacer (2026-12-13; older forearm and palm)

`rigid_spacer.py` builds a stand-in for the whole wrist, locked straight (q = 0), so the hand and forearm can be
tested before the wrist is built (owner's request):

- **`wrist_spacer`** (one print, PETG, ~55 g): the forearm top's comb plate at the bottom (same 36 comb holes, same
  4 × M3 inserts from below at (±9.5, ±19.5), so it bolts onto the bay's transition like the wrist), a hollow column
  the 32 sheaths run straight through (threading windows front and back), and the palm flange's clamp pocket and
  4 palm inserts at (±23.4, ±8) on top. The palm sits exactly where the wrist holds it at q = 0.
- **`side_plug_R/L`** (PETG, ~15 g each): three walls that close the transition's side openings for the wrist's
  actuator modules, flush with the shell. Each stands on the lane plate; a lip on each side lies in a 1.2 mm rebate
  of the shell and takes 2 × M2 × 8 into bosses inside the transition (4 per plug); the comb plate closes it on top.
- The real **`module_R/L`** fasten the same way (2026-12-14): same lips, same rebates, same 4 screws. Their old
  2 M3 foot screws into the 3 mm lane plate had no anchor and no driver access, so they are gone.
- Same clamp plates and lid as the wrist. To fit the wrist later: unbolt the palm, take out the clamp stack, unbolt
  the spacer and the plugs.

- **`wrist_spacer_palm_v2`** (2026-12-13): the same spacer for the owner's **Palm v2** (Fusion "Palm v2" /
  palm_chassis: 4 × M3 at (±19, −7.5 / +7), a 16 × 16 window, widened to 19 × 16 in Palm v2 and 20 × 16 in the spacer, no clamp). Made directly in Fusion (top filled, Palm
  v2's window and inserts cut) and exported from there to `out/rigid/wrist_spacer_palm_v2.stl/.step`;
  `make_spacer_palm_v2()` builds the same shape (`python rigid_spacer.py palm_v2`). Checked in Fusion: the holes line
  up and the palm sits flat on it (no overlap).

Run `uv run --no-project --with cadquery --with numpy --with shapely python -u rigid_spacer.py` (~15–20 min, mostly
the clash check against the bay, the palm, the clamp stack and the sheaths). Output: `out/rigid/` (V1 world frame);
`summary.json` is checked by `tests/test_wrist.py`.

## Open points

- Not printed or tested: tune `PRESS`; check the lead screw's efficiency (0.55 assumed, greased brass on steel).
- A lead-8 screw is back-drivable: unpowered, the hand's weight can turn it (through the HLS gearbox). Fine for now;
  the wrist must be homed at power-up anyway.
- The far corners of the hard-stop rectangle only have ~0.37 N·m continuous flex torque: enough to move the hand,
  not to hold a heavy load there.
- The coupler's M2 pins take only torque; the push goes through the MR128ZZ into the bearing plate (153 N peak, about
  a quarter of its static rating). Check the module's plate for creep in PETG; print the modules in PA-CF if it bends.
- The ring's strength is not calculated yet (7 mm tall; the rods push the palm with up to ~150 N each).
