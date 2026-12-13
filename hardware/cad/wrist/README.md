# Tendra Hand wrist (CadQuery, 2026-12-03; cable drive 2026-12-11)

A 2-DOF wrist for the new palm (`hardware/cad/palm/`): **flexion ±50°** (hard stops ±52°) and **deviation −30…+20°**
(stops −32/+22°). Since 2026-12-11 (owner) it is **cable driven**: the two wrist HLS3606M servos sit in the
hand-servo bay (servos 17 and 18, `../forearm/`) and pull four strands; the wrist itself is only a slim hollow
cardan, about the size of a human wrist. All 32 tendon sheaths pass through its middle as a flat 9 × 4 bundle.
Everything is code CAD: every size is a named number in [`wrist_params.py`](wrist_params.py).

```
uv run --no-project --with cadquery --with numpy --with shapely python hardware/cad/wrist/wrist.py   # ~6 min
uv run --no-project --with cadquery --with numpy --with shapely python hardware/cad/wrist/wrist.py --quick
uv run --no-project --with numpy python hardware/cad/wrist/kinematics.py              # numbers only (seconds)
uv run pytest hardware/cad/tests/test_wrist.py
```

Outputs in `out/` (V1 world frame, like the palm): one STEP + STL per printed part, `wrist_assembly.step` (all parts
incl. bought parts and the sheaths as simple solids, git-ignored) and `wrist_summary.json` (all numbers and check
results). The palm's interface numbers (wrist centre, base face, 4 × M3, bundle window, clamp top, cell pitch) are
read from `hardware/cad/palm/params.py`, never copied.

## Why it changed (2026-12-11)

The old wrist carried both servos, a 17:1 two-stage gear train, cranks and rods inside an 80 × 87 mm forearm top: far
bulkier than a human wrist (~55 × 40 mm) or the hands it is compared with (1X NEO, Optimus). Moving the motors into
the forearm bay and driving the joint with cables, like the fingers, leaves only the joint at the wrist.

## How it works (for a learner)

- **Cardan (universal joint):** a ring sits between palm and forearm. The forearm holds it on two pins along Y
  (**deviation**, side to side); the ring holds the palm on two pins along X (**flexion**, toward the palm). Both axes
  cross at one point, the wrist centre. The ring is hollow, so the tube bundle passes straight through the middle,
  where bending the wrist changes the tube lengths least.
- **Four strands, two servos, one diagonal pair each:** servo R pulls the front-right strand and lets out the
  back-left one; servo L the front-left and back-right. Both servos turning the same way → flexion; opposite →
  deviation. So both servos always share the load of each motion (like the old crank drive, without gears).
- **2:1 tackle at each corner:** each strand comes up from the forearm, wraps half round a polished steel dowel on a
  fork of the palm's lug, and goes back down to a fixed dead end beside its stop. The palm feels twice the strand
  pull, at half the speed: the same trick as a pulley block for lifting.
- **Antagonistic loops:** each servo's two strands are one loop on its spool. If the wrist geometry made the loop
  longer at some pose, the line (which barely stretches) would be overloaded; the stops were placed so the loop only
  ever gets slightly shorter (≤ 0.8 mm slack at the corners of the range, 0 at the centre; at most 0.06 mm
  longer, which adds ~2 N).
- **Crossing under the stops:** each servo pulls two diagonally opposite corners, but both its strands leave the
  servo on the same side of the arm (both wrist servos sit on the bay's +x side). So under each live stop the strand
  runs as bare line over two small ball bearings (MR63ZZ) in a rail of the forearm frame: bearing 1 *is* the stop (the
  strand meets it at z −70 and turns horizontal), a straight track, bearing 2 turns it down into its PTFE sheath. The
  diagonal tracks run along the front and back walls, outside the sheath bundle. With the tackle either leg of a
  corner can be the pulled one; the back-right corner pulls its outer leg so the two +x tracks stay 4 mm apart.
- **Tension (no ratchet):** the wrist servos carry plain drums. Each dead leg goes down its hole, under a 2 mm steel
  rod, through a printed slider (`dead_slider`, 5.2 × 4 × 6.7) and is knotted in a recess on its wall side. An
  M2 × 10 from outside the back wall (or the frame's low front band) runs 3.5 mm above the strand through a hex nut
  dropped into the slider's top slot, and pulls the slider toward the wall: 4.4–5.8 mm of take-up per corner. The
  pocket stops the slider turning; the screw never reaches the rod.
- **Working envelope:** like a human wrist, full flexion and full deviation are not combined: the firmware keeps the
  pose inside a rounded rectangle (superellipse, power 3; corners at ±41.3° flex with −25.4° / +17.5° dev). The hard
  stops stay rectangular, and the printed parts clear each other over the whole rectangle.
- **Angle at power-up:** the HLS remembers only its single-turn angle, and a wrist spool turns about two turns over
  the range. So each joint has its own absolute sensor: a diametric magnet glued on a pin end and an MT6701 board
  over it (flex: +x palm lug; dev: back forearm lug). At boot the firmware reads both and sets the servo counts.

## Key numbers

| | |
|---|---|
| Joint section (ring + lugs) | x 61 (palm lugs) / y 47.2 (dev lugs) mm; forearm top 59 × 50 mm (was 80 × 87) |
| Ring | opening 28.8 × 27.2, wall 4.5, z −4.5…+2.5 (7 mm tall) |
| Strand anchors (dowel centres) | x ±26, y ±15, z 0 (palm frame) |
| Strand stops (forearm top) | live leg x ±22, y ±9.3 (back-right: x 26, y 10.7, its outer leg), z −70; dead ends beside them |
| Sheath exits (frame bottom, z −88) | servo R: (15, 20), (22, 5); servo L: (26, −5), (15, −20) (`CROSS_EXIT`) |
| Spool | plain drum r 3.5 mm on each wrist servo, 0.4 mm UHMWPE line |
| Flex torque, straight wrist | 1.74 N·m continuous (HLS rated) / 3.83 N·m peak (torque limit 55 %) |
| Flex torque, everyday range (±30° / −15…+10°) | ≥ 1.33 / 2.94 N·m (target 1.3 / 2.5) |
| Flex torque, worst pose in the envelope | 0.94 / 2.07 N·m (at the envelope corners) |
| Deviation torque | ≥ 2.9 / 6.3 N·m everyday, ≥ 2.49 / 5.5 in the envelope |
| Speed (no load) | flex ≥ 78°/s, dev ≥ 41°/s |
| Strand force at the torque limit | 92 N (line breaks ~185 N knotted); 185 N on each dowel |
| Loop length change | −0.80 … +0.06 mm |
| Spool travel | ±655° (inside the HLS ±7-turn window) |

Continuous = the HLS rated torque (0.147 N·m, Feetech's life-test load); peak = the firmware torque limit
(`SERVO_TORQUE_LIMIT` 0.55 of stall). Friction in the sheaths (≈70° of bends, μ 0.15), round the dowels (μ 0.1) and
over the two crossing bearings (0.98 each) is included (efficiency 0.69). Toward the stops each strand's lever shrinks (it acts like a crank: lever ∝ cos of
the angle), which is why the corners are weaker than the middle.

## Parts (BOM)

Printed (all in `out/`, PA-CF or PETG): `wrist_ring`, `palm_flange` (clamp pocket + bridges + both flex lugs with the
anchor forks), `clamp_plate_1…4` + `clamp_lid` (laminated sheath clamp, pressed into the flange pocket),
`dev_lug_B` / `dev_lug_F`, `forearm_frame` (deck, walls, four crossing rails, four dead-end adjusters, comb plate),
`front_cover` (upper part; the frame has its own low front band), `dead_slider` (print 4: one shape for all corners).

Bought:

| Qty | Part | Where |
|---|---|---|
| 4 | 684ZZ bearing 4 × 9 × 4 | palm flex lugs, forearm dev lugs |
| 4 | dowel ISO 8734 4 × 10 | cardan pins, pressed into the ring |
| 4 | dowel ISO 8734 2 × 6 | stop pins, pressed into the ring |
| 4 | dowel ISO 8734 3 × 12, polished | strand anchors, pressed through the fork cheeks |
| 8 | washer DIN 125 M3 (3.2 × 7 × 0.5), stainless | on the anchor dowels, against the cheeks |
| 4 | shim washer 4 × 8 × 0.5 | ring ↔ lug gap |
| 2 | diametric magnet Ø4 × 2 (N35) | on the +x flex pin end and the back dev pin end |
| 2 | MT6701 (or AS5600) board 14 × 9 | flex + dev angle |
| 8 | MR63ZZ bearing 3 × 6 × 2.5 | crossing idlers (2 per corner) |
| 8 | steel pin 3 × 8 (dowel ISO 8734) | idler axles, pressed through the rails |
| 4 | steel rod 2 × 6 | dead-end turning rods |
| 4 | M2 × 10 pan head + M2 hex nut | dead-end adjusters (nut in the slider's top slot) |
| 4 | PTFE tube 1 × 2 | wrist sheaths, stop → wrist servo in the bay |
| 4 + 4 + 4 | M3 × 8 (palm), M3 × 10 (lugs), M3 heat-set inserts ×12 | |
| 2 | M3 set screw / 2 × M2 × 4 self-tapping per sensor | |

## Print settings

0.2 mm layers, 6 perimeters (2.4 mm walls), 40 % gyroid. PA-CF dried before printing. Bearing seats and dowel holes
are printed at nominal − 0.1 (press, `PRESS`); slide fits + 0.25 (`CLEAR_SLIDE`). Print a test ring first and tune
`PRESS`. Heat-set inserts at 4.0 mm. In every part the pin and dowel loads run in the layer plane.

## Assembly and tensioning order

1. Press the 684s into the four lugs and the 4 × 10 pins and 2 × 6 stop pins into the ring; heat-set the inserts.
2. Cardan: ring between the dev lugs (shim washers), pins into the lug bearings; the flange over the ring, pins into
   its bearings. It must move freely and stop at ±52 / −32 / +22.
3. Anchors: per fork, a washer, the strand's loop, the second washer, then press the 3 × 10 dowel through both cheeks.
4. Bolt the dev lugs onto the frame's deck from inside (M3 × 10 up into their inserts).
5. Sheaths: thread the 32 tubes through the comb and the flange floor, lay each row into its clamp plate, close with
   the lid and press the stack into the pocket. Cut each tube at its q = 0 length + 7 mm.
6. Wrist strands: knot each strand in its drum (servo at its centre position), up its sheath into the bore under
   idler 2, over idler 2 and along the track (laid in from above), round idler 1 and up to the dowel, back down the
   dead-end hole, under the rod, through the slider's lower hole, knot it in the recess. Drop the nut into the
   slider's slot, set the slider in its pocket and screw the M2 × 10 in from outside the wall. Drop the idlers in, press their pins. Tension at q = 0 with
   the four M2 adjusters (both strands of a servo equally).
7. Magnets on the pin ends, sensor boards on their posts (chip toward the magnet, 1 mm gap).
8. Bolt the palm onto the lug tops (4 × M3 × 8, ball-end key from the open back), front cover on.
9. Calibrate: torque limit 55 %, multi-turn mode; move to flex 0 / dev 0, store both sensor angles and the servo counts.

## Checks (all in code)

- `pytest hardware/cad/tests/test_wrist.py` (numpy, seconds): interface numbers equal the palm's; servo numbers from
  `forearm/params.py`; torque targets in the everyday range and a 0.6 N·m floor up to the stops; no control
  singularity; strand and dowel loads; the loop stretches ≤ 0.1 mm and slackens ≤ 2 mm; spool travel and speed; strand tilt at
  the stops ≤ 10°; the crossings (exits on the servos' side beside the funnel, tracks ≥ 3.5 mm apart, rails clear of the
  bundle to the hard stops); dead-end take-up ≥ 4 mm; inside the envelope every strand ≥ 1 mm from the sheath
  bundle and ≥ 0.5 mm from the ring (`ring_clearance`, 0.72); bend radius ≥ 15 mm and the bundle inside the ring; the clamp pocket swings inside the ring; rotation order.
- `wrist.py` (CAD): all parts valid; interference of every part against every other part and the palm chassis at the
  15-pose rectangle grid (to the hard stops) plus the four envelope corners; the eight strand legs as solids inside
  the envelope. Results: all clear at all 19 poses (15 grid + 4 envelope corners), strands included.
- Hard stops: 2° inside each stop the stop pins touch nothing; 2° past it they hit the slot end.
- Sanity: the check reports an overlap when the ring is pushed 3 mm into a lug, and nothing in place.

## Interface notes

- Palm: 4 × M3 into inserts in the flange's lug tops at (±23.4, ±8) from W (`palm/params.py` `FLANGE_BOLTS`); the
  palm keeps out of the ring and dev lugs (`HEEL_ZONES`).
- Bay (`../forearm/`): the frame bottom at z −88 (W frame; comb −84, lowered 8 mm for the crossing rails) is the
  interface: comb holes, `INTERFACE_OPEN`, 4 × M3 inserts at `INTERFACE_BOLTS`, and the four wrist sheaths entering
  at `WRIST_SHEATHS` (= `CROSS_EXIT`). Wrist servos 17/18 (bay slots AW / BW) use a plain drum r 3.5
  (`WRIST_SPOOL_R`).

## Open points

- Not printed or tested: tune `PRESS`; measure the sheath and dowel friction (μ estimates); check the line on the
  3 mm dowel for wear (D/d 7.5).
- The firmware must keep the pose inside the envelope (`ENVELOPE_P`) and set the 55 % torque limit on servos 17/18.
- The 2:1 tackle halves the speed: 78°/s flex is enough for manipulation but slower than the old drive (156°/s).
- The ring's strength is not calculated yet: it is only 7 mm tall (the palm passes over it), and at the torque limit
  the strands press the palm onto it with up to ~370 N. Rough estimate ~40 MPa bending in the ring arms: print in
  PA-CF and check with a load test (or an FEA) before trusting peak torque.
- Unpowered, the wrist can fall into a rectangle corner; there the slack strands may touch the ring lightly (no load).
