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

## Fewer kinds of parts, shorter (2026-12-13)

Owner: no angle sensors for now; use only bearings the hand already uses; 2 mm aluminium pins for small pins; as
slim and short as possible. So the wrist now has **two bearing types** (MR84ZZ 4 × 8 × 3 for the cardan and the
tackle pulleys, MR63ZZ 3 × 6 × 2.5 for the crossings, as at the thumb), **no dowels, shims, washers, magnets or
sensor boards**, and every axle is a headless set screw flush with its part (nothing sticks out). The tackle now
turns round a ball-bearing pulley instead of a polished dowel: less friction (efficiency 0.69 → 0.78, flex torque
+13 %) and a gentler bend for the line (D/d 20 instead of 7.5). The stops and the comb moved up 8 mm (z −62 / −76),
then 12 mm more (owner, same day: "make it shorter"; z −50 / −64): the forearm top box is 41.5 mm tall (was 53.5,
first 61.5) and the whole forearm 20 mm shorter. Inside the working envelope the tubes bend at R ≥ 15; only at the
corners of the hard-stop rectangle (unpowered, no load) do they reach R 12. Every axle can now be fitted from outside
the frame, the dead ends have open slots and push-in pins, and each strand ends in a stopper knot in a pocket.
Then (owner, same day) no tensioning in the wrist: the wrist servos carry the hand's ratchet spool (r 5), the dead
ends are fixed knots and the tension sliders, M2 screws and nuts are gone. That costs 30 % continuous torque (the
spool is bigger) but no peak torque (the wrist servos' torque limit went up from 55 to 78 %, the same 92 N on the
line), and the wrist is 43 % faster.
Last (owner, same day): the forearm top box could not be assembled as one closed print, because the back
corners' bearings and knot pits sat 30–43 mm deep under the top deck. So the **deck is now a separate plate**
(`forearm_deck`, 4 countersunk M3 into inserts in four corner posts) and the frame is an open tray: every bearing
pocket, track and knot pit is reached straight from above while the wrist tendons go in.

## How it works (for a learner)

- **Cardan (universal joint):** a ring sits between palm and forearm. The forearm holds it on two pins along Y
  (**deviation**, side to side); the ring holds the palm on two pins along X (**flexion**, toward the palm). Each
  pin is an M4 set screw in the ring that runs in an MR84ZZ bearing in the lug. Both axes
  cross at one point, the wrist centre. The ring is hollow, so the tube bundle passes straight through the middle,
  where bending the wrist changes the tube lengths least.
- **Four strands, two servos, one diagonal pair each:** servo R pulls the front-right strand and lets out the
  back-left one; servo L the front-left and back-right. Both servos turning the same way → flexion; opposite →
  deviation. So both servos always share the load of each motion (like the old crank drive, without gears).
- **2:1 tackle at each corner:** each strand comes up from the forearm, wraps half round a pulley (an MR84ZZ on an M4
  set screw) in a fork of the palm's lug, and goes back down to a fixed dead end beside its stop. The palm feels twice the strand
  pull, at half the speed: the same trick as a pulley block for lifting.
- **Antagonistic loops:** each servo's two strands are one loop on its spool. If the wrist geometry made the loop
  longer at some pose, the line (which barely stretches) would be overloaded; the stops were placed so the loop only
  ever gets slightly shorter (≤ 1.1 mm slack at the corners of the range, 0 at the centre; never longer).
- **Crossing under the stops:** each servo pulls two diagonally opposite corners, but both its strands leave the
  servo on the same side of the arm (both wrist servos sit on the bay's +x side). So under each live stop the strand
  runs as bare line over two small ball bearings (MR63ZZ) in a rail of the forearm frame: bearing 1 *is* the stop (the
  strand meets it at z −50 and turns horizontal), a straight track, bearing 2 turns it down into its PTFE sheath. The
  diagonal tracks run along the front and back walls, outside the sheath bundle. With the tackle either leg of a
  corner can be the pulled one; the back-right corner pulls its outer leg so the two +x tracks stay 4 mm apart.
- **Tension at the servo:** the wrist servos carry the same ratchet spool as the hand (r 5): turn its tensioner
  to take up slack, 0.35 mm per click. The wrist's dead ends are fixed anchors: each dead leg drops into an
  open-top slot, turns under a 2 mm aluminium pin (pushed in across the slot after the strand is laid in), goes
  through a 0.9 mm hole in a 2 mm solid bridge and ends in a **stopper knot** in an open-top pit behind it
  (2.8 × 3, 1.3 deep under the strand). The knot is bigger than the hole, so it cannot pull back through.
- **Working envelope:** like a human wrist, full flexion and full deviation are not combined: the firmware keeps the
  pose inside a rounded rectangle (superellipse, power 3; corners at ±41.3° flex with −25.4° / +17.5° dev). The hard
  stops stay rectangular, and the printed parts clear each other over the whole rectangle.
- **Angle at power-up (no sensors for now):** the HLS remembers only its single-turn angle, and a wrist spool turns
  about two turns over the range. So the wrist is homed like the hand: start with it straight (q = 0) and set both
  servos' multi-turn counts there. (Absolute sensors can come back later: the pin ends are reachable from outside.)

## Key numbers

| | |
|---|---|
| Joint section (ring + lugs) | x 61.4 (palm lugs) / y 47.2 (dev lugs) mm, nothing outside; forearm top 59 × 50 mm (was 80 × 87) |
| Ring | opening 28.8 × 27.2, wall 4.5, z −4.5…+2.5 (7 mm tall) |
| Strand pulleys (centres) | x ±26.5, y ±15, z 0 (palm frame); legs leave them 4.2 either side |
| Strand stops (forearm top) | live leg x ±22, y ±9.3 (back-right: x 26, y 10.7, its outer leg), z −50; dead ends beside them |
| Sheath exits (frame bottom, z −68) | servo R: (15, 20), (22, −0.5); servo L: (26, 2.2), (15, −20) (`CROSS_EXIT`) |
| Spool | the hand's ratchet spool, r 5 mm, on each wrist servo; 0.4 mm UHMWPE line |
| Flex torque, straight wrist | 1.37 N·m continuous (HLS rated) / 4.27 N·m peak (torque limit 78 %) |
| Flex torque, everyday range (±30° / −15…+10°) | ≥ 1.04 / 3.26 N·m (target 1.0 / 2.5; continuous was 1.3 with the r 3.5 drum) |
| Flex torque, worst pose in the envelope | 0.72 / 2.24 N·m (at the envelope corners) |
| Deviation torque | ≥ 2.3 / 7.2 N·m everyday, ≥ 1.95 / 6.1 in the envelope |
| Speed (no load) | flex ≥ 111°/s, dev ≥ 58°/s |
| Strand force at the torque limit | 92 N (line breaks ~185 N knotted); 185 N on each pulley (MR84 C0 ~250 N) |
| Loop length change | −1.13 … 0 mm |
| Spool travel | ±461° (inside the HLS ±7-turn window) |

Continuous = the HLS rated torque (0.147 N·m, Feetech's life-test load); peak = the firmware torque limit
(`SERVO_TORQUE_LIMIT` 0.78 of stall on servos 17/18). Friction in the sheaths (≈70° of bends, μ 0.15), round the tackle pulley (0.96) and
over the two crossing bearings (0.98 each) is included (efficiency 0.78). Toward the stops each strand's lever shrinks (it acts like a crank: lever ∝ cos of
the angle), which is why the corners are weaker than the middle.

## Parts (BOM)

Printed (all in `out/`, PA-CF or PETG): `wrist_ring`, `palm_flange` (clamp pocket + bridges + both flex lugs with the
anchor forks), `clamp_plate_1…4` + `clamp_lid` (laminated sheath clamp, pressed into the flange pocket),
`dev_lug_B` / `dev_lug_F`, `forearm_frame` (the open tray: comb plate, walls, four corner posts, four crossing
rails, four dead-end anchors), `forearm_deck` (the top plate the dev lugs bolt to), `front_cover` (upper part; the
frame has its own low front band).

Bought:

| Qty | Part | Where |
|---|---|---|
| 8 | MR84ZZ bearing 4 × 8 × 3 | 4 cardan (palm flex lugs, forearm dev lugs) + 4 tackle pulleys |
| 8 | MR63ZZ bearing 3 × 6 × 2.5 | crossing idlers (2 per corner; the thumb's cmc_rot idler) |
| 4 | M4 × 8 set screw | cardan axles, in M4 inserts in the ring |
| 4 | M4 × 8 set screw | pulley axles, thread-formed into the fork cheeks |
| 8 | M3 × 6 set screw | idler axles, thread-formed into the rails |
| 8 | 2 mm aluminium pin | 4 stop pins cut to 6 (pressed into the ring) + 4 dead-end turning pins cut to 5 |
| 4 | PTFE tube 1 × 2 | wrist sheaths, stop → wrist servo in the bay |
| 4 + 4 | M3 × 8 (palm), M3 × 10 (dev lugs) | |
| 4 + 18 | M4 heat-set insert (short, 4 deep), M3 heat-set inserts | ring axles; palm flange, dev lugs, bay interface, 4 deck + 2 front-cover in the corner posts |
| 4 | M3 × 8 countersunk | deck onto the corner posts |
| 2 | M3 × 6 | front cover |

Use medium threadlocker on every set screw.

## Print settings

0.2 mm layers, 6 perimeters (2.4 mm walls), 40 % gyroid. PA-CF dried before printing. Bearing seats and pin holes
are printed at nominal − 0.1 (press, `PRESS`); slide fits + 0.25 (`CLEAR_SLIDE`). Print a test ring first and tune
`PRESS`. Heat-set inserts at 4.0 mm. In every part the axle loads run in the layer plane.

## Assembly order

The wrist is built as two halves that meet at the deck: the **top half** (deck, dev lugs, cardan, palm flange) and
the **tray** on the forearm. The wrist tendons go in while the top half is held about 3 cm above the tray, so
everything inside the tray is open from above.

1. **Prepare.** Press the four cardan MR84s into the lugs from their inner faces and the 2 mm stop pins into the
   ring. Heat-set the inserts: M4 in the ring; M3 in the palm flange, the dev lugs, the tray's four corner posts
   (top) and two front posts (front) and the tray bottom (bay interface).
2. **Top half.** Bolt the dev lugs onto the deck (M3 × 10 from under the deck up into their inserts). Ring between
   the lugs, flange over the ring; drive each M4 × 8 set screw from outside through the lug's key hole and the
   bearing into the ring's insert until it is flush inside the bearing. It must move freely and stop at
   ±52 / −32 / +22.
3. **Tray onto the bay** (4 × M3 up from the transition's front window into the tray's bottom inserts). The four
   wrist PTFE sheaths come up into their bores under idler 2; the 32 hand tubes stand up through the comb.
4. **Top half above the tray.** Hold it ~3 cm above (two 30 mm blocks on the tray walls, or a helper), the 32 hand
   tubes loosely through the deck opening and the flange floor (not clamped yet).
5. **Each wrist tendon** (start with a long piece, ~50 cm):
   1. **Knot first.** Tie the stopper knot (below) at one end. Put the other end down into the knot pit and push it
      through the bridge's 0.9 hole, lay it along the slot, pull it until the knot sits against the bridge. Push
      the 2 mm pin in across the slot (from outside the side wall; the back-right one from the tray's middle), so
      the line runs under it, and lead the line up out of the dead-end hole.
   2. **Over the pulley.** Up through its slot in the deck, over the pulley's place in the fork: drop the MR84 in on
      top of the line and screw its M4 × 8 set screw in from the outer cheek until flush. Down through the other
      slot.
   3. **Crossing.** Lay the line in the bottom of idler 1's pocket and drop the MR63 in on top of it (the line
      wraps under idler 1); along the open track; drop idler 2 into its pocket and lay the line over it, down into
      the bore. Fit both M3 × 6 set screws **from outside the tray** through the Ø3.4 access holes (1.5 mm key).
   4. **Down to the bay.** Push the end down the PTFE sheath (dip the tip in superglue, cut it at an angle) until it
      comes out at the bay's stop shelf. Leave it loose for now.
6. **Close.** Lower the top half onto the tray (the hand tubes slide up through the flange floor) and fit the four
   countersunk M3 × 8 deck screws. Clamp the 32 tubes: lay each row into its clamp plate, lid on, press the stack
   into the flange pocket, cut each tube at its q = 0 length + 7 mm.
7. **Tie at the servo and tension.** Pull each wrist tendon taut by hand from the bay end, take it round its rod and
   tie it in its ratchet spool's anchor tunnel, like a hand strand (`../forearm/README.md`). Then wind the two
   wrist spools' ratchets at q = 0 until a strand plucks with a low note and the wrist has no play by hand.
8. **Palm and cover.** Bolt the palm onto the lug tops (4 × M3 × 8, ball-end key from the open back); front cover
   on (2 × M3 × 6 into the front posts).
9. **Calibrate:** torque limit 78 % on servos 17/18, multi-turn mode; hold the wrist straight (flex 0 / dev 0) and
   store both servo counts. Home the same way at every power-up.

**Stopper knot** for 0.4 mm UHMWPE: a triple overhand (make a loop, pass the end through it three times, pull
tight: about Ø1.8, twice the 0.9 hole). Cut the tail to 2 mm and melt it into a small ball with a lighter (UHMWPE
melts, it does not burn away). If a knot ever slips, put a 5 mm piece of the 2 mm aluminium pin across the line in
the pit and knot over it (a toggle).

## Checks (all in code)

- `pytest hardware/cad/tests/test_wrist.py` (numpy, seconds): interface numbers equal the palm's; servo numbers from
  `forearm/params.py`; torque targets in the everyday range and a 0.6 N·m floor up to the stops; no control
  singularity; strand and pulley loads; the loop stretches ≤ 0.1 mm and slackens ≤ 2 mm; spool travel and speed; strand tilt at
  the stops ≤ 13°; the crossings (exits on the servos' side beside the funnel, tracks ≥ 3.5 mm apart, rails clear of the
  bundle to the hard stops: 0.3 mm inside the envelope, ≥ 0 at the hard stops); dead-end anchors (knot ≥ 2 × the hole, the pit fits the knot
  and stays inside the block, bridge ≥ 1.8 mm); inside the envelope every strand ≥ 1 mm from the sheath
  bundle and ≥ 0.5 mm from the ring (`ring_clearance`, 0.82); bend radius ≥ 15 mm in the envelope (≥ 12 at the hard stops) and the bundle inside the ring; the clamp pocket swings inside the ring; rotation order.
- `wrist.py` (CAD): all parts valid; interference of every part against every other part and the palm chassis at the
  15-pose rectangle grid (to the hard stops) plus the four envelope corners; the eight strand legs as solids inside
  the envelope. Results: all clear at all 19 poses (15 grid + 4 envelope corners), strands included.
- Hard stops: 2° inside each stop the stop pins touch nothing; 2° past it they hit the slot end.
- Bought parts at q = 0: idlers, axles, turning pins and the knots against each other and the frame.
- Assembly access (checked with shapely when designed, kept in `IDLER_ACCESS`): every idler's access hole runs to
  the outside without crossing another idler, track, strand hole or screw.
- Sanity: the check reports an overlap when the ring is pushed 3 mm into a lug, and nothing in place.

## Interface notes

- Palm: 4 × M3 into inserts in the flange's lug tops at (±23.4, ±8) from W (`palm/params.py` `FLANGE_BOLTS`); the
  palm keeps out of the ring and dev lugs (`HEEL_ZONES`).
- Bay (`../forearm/`): the frame bottom at z −68 (W frame; comb −64) is the
  interface: comb holes, `INTERFACE_OPEN`, 4 × M3 inserts at `INTERFACE_BOLTS`, and the four wrist sheaths entering
  at `WRIST_SHEATHS` (= `CROSS_EXIT`). Wrist servos 17/18 (bay slots AW / BW) use the hand's ratchet spool, r 5
  (`WRIST_SPOOL_R`).

## Open points

- Not printed or tested: tune `PRESS`; measure the sheath friction (μ estimate). Set screws as axles run on their
  thread in the bearing bores: fine for a slow joint, but check for play after a few hours.
- At peak torque the pulleys (185 N) are near the MR84's static rating and the crossing idlers (~130 N) above the
  MR63's (~90 N): fine for short peaks, not for holding peak torque for long.
- No angle sensors: the wrist must be homed straight at every power-up.
- The firmware must keep the pose inside the envelope (`ENVELOPE_P`) and set the 78 % torque limit on servos 17/18 (the hand servos' ~75 % cap is similar).
- The 2:1 tackle halves the speed: 111°/s flex is enough for manipulation (the old geared drive: 156°/s).
- The ring's strength is not calculated yet: it is only 7 mm tall (the palm passes over it), and at the torque limit
  the strands press the palm onto it with up to ~370 N. Rough estimate ~40 MPa bending in the ring arms: print in
  PA-CF and check with a load test (or an FEA) before trusting peak torque.
- Unpowered, the wrist can fall into a rectangle corner; there the slack strands may touch the ring lightly and the
  tubes bend at R 12 (no load). Before printing, bend one PTFE tube round a 24 mm rod: it must not kink.
- Knots in UHMWPE creep a little in the first days: re-tension at the wrist spools' ratchets after the first few hours of use.
