# Tendra Hand wrist (CadQuery, 2026-12-03; HLS3606M drive 2026-12-07)

A 2-DOF wrist for the new palm (`hardware/cad/palm/`): **flexion ±50°** (hard stops ±52°) and **deviation −30…+20°**
(stops −32/+22°), driven by two Feetech **HLS3606M** servos in the forearm (since 2026-12-07; all hand and wrist servos are
HLS3606M, numbers read from [`../forearm/params.py`](../forearm/params.py)). All 32 tendon sheaths pass through the
middle of the wrist. Everything is code CAD: every size is a named number in [`wrist_params.py`](wrist_params.py).

```
uv run --no-project --with cadquery --with numpy --with shapely python hardware/cad/wrist/wrist.py   # ~5 min
uv run --no-project --with cadquery --with numpy --with shapely python hardware/cad/wrist/wrist.py --quick
uv run --no-project --with numpy python hardware/cad/wrist/kinematics.py              # numbers only (~1 min)
uv run --no-project --with numpy python hardware/cad/wrist/kinematics.py --optimise 1 # search the drive geometry
uv run pytest hardware/cad/tests/test_wrist.py
```

Outputs in `out/` (in the V1 world frame, like the palm): one STEP + STL per printed part, `wrist_assembly.step`
(all parts incl. bought parts and the sheaths as simple solids, git-ignored) and `wrist_summary.json` (all numbers
and check results). The palm's interface numbers (wrist centre, base face, 4 × M3, bundle window, clamp top) are
read from `hardware/cad/palm/params.py`, never copied.

## How it works (for a learner)

**The cardan (universal joint).** Two hinges whose axes cross at one point, the wrist centre W. The forearm holds a
**ring** on two pins along Y (the outer axis: deviation, the hand tilts toward the thumb or the little finger).
The palm hangs in the ring on two pins along X (the inner axis: flexion, the hand bends toward the palm). So the
palm's orientation is `R = Ry(dev) · Rx(flex)`. The ring is **hollow** (21 × 38 mm opening) so all the tendon
sheaths can pass straight through the middle, where they bend least. Each pin is a 4 mm steel dowel pressed
into a lug and running in a 624ZZ ball bearing pressed into the ring.

**The drive (2-RSS).** Each servo turns a crank (R = revolute joint), the crank pushes/pulls a rod with a
ball joint at each end (S = spherical), and the rod's top end is fixed to the palm. Two such legs drive two
joint angles: if both rods push up together the hand flexes, if one pushes and the other pulls it deviates. So
**both servos share both motions**, and the full torque of both is available for flexion. The HLS3606M is small
and weak (0.147 N·m rated, 0.588 N·m stall), so between servo and crank sits a **two-stage spur gear train,
17.07:1**: a 12-tooth pinion bolted to the servo horn drives a 64-tooth gear on an idler shaft (stage 1, module
0.5), and a 15-tooth pinion on the same shaft drives the 48-tooth gear on the crank (stage 2, module 0.8). A
gear pair multiplies torque by its tooth ratio and divides speed by it; two stages in a row multiply:
64/12 × 48/15 = 17.07. Each mesh loses ~3 % to friction, so the train gives 0.94 × 17.07 ≈ 16 × the servo torque.
At the palm end a rod end cannot tilt far enough (the rod swings up to ~41° sideways relative to the palm as
the hand deviates; a rod end allows 13–25°). So the palm end has a small **gimbal**: a printed fork ("swivel")
that turns on a 4 mm stub in a 684ZZ bearing about the palm's X axis, and the rod end sits in the fork on a screw
across it. Fork + rod end together are a tiny universal joint.

**Knowing the angle at power-up.** The HLS has an absolute magnetic encoder, but only over one servo turn;
with 17:1 the servo turns ~4.9 times over the crank's range, and the servo forgets the turn count when the power
goes off. The idler shaft turns only 48/15 = 3.2 × the crank, i.e. ~332° over the crank's whole range, so a
magnet on the idler shaft's inner end and a magnetic angle sensor (MT6701 or AS5600) on the drive plate read the
crank angle **absolutely**. At boot the firmware reads both sensors, works out the crank angles and from them
how many turns each servo is from its centre, and writes that into the servo's multi-turn position. Nothing
has to move.

**Bowden sheaths.** Each tendon runs inside a PTFE tube (1 × 2 mm). The tube carries the tendon's push-back force
from the forearm servo to the finger, so the tendon length does not change when the wrist moves, as long as the
tube's *own* length between its two ends stays the same and it is not bent too tightly (R ≥ 15 mm, or friction
and wear rise sharply). At the wrist the 32 tubes are held in a **laminated clamp** in the palm flange (one
printed plate per row, U-grooves that pinch each tube 0.1 mm, the next plate is the lid), hang **free** across the
joint (about 81 mm) and slide through a **comb** in the forearm 76 mm below the wrist centre. Free tubes take the
gentlest shape on their own; the model (`kinematics.bundle_tubes`) computes that shape and checks the radius.

## Layout and key numbers

Coordinates: wrist frame (origin = wrist centre W, axes as the V1 world; +Z toward the fingers, −Y = palm side).

| Item | Value |
|---|---|
| Range / hard stops | flex ±50° / ±52°, dev −30…+20° / −32…+22° |
| Servos | 2 × Feetech HLS3606M (6 V: 0.147 N·m rated, 0.588 N·m stall, 111 rpm) |
| Gear train (per side) | 12:64 m0.5 + 15:48 m0.8 = **17.07:1**, efficiency ~0.94 (2 × 0.97) |
| Flexion torque (both servos) | **1.33 N·m continuous** (rated torque), **2.65 N·m peak** at the 50 % servo torque limit (5.3 at stall) |
| Deviation torque | 3.74 N·m continuous, 7.5 N·m peak at the limit (15 at stall) |
| Wrist speed (no load) | crank 39°/s; flexion ≥ 74°/s (median 90), deviation ≥ 25°/s (median 37) |
| Transmission angle (worst pose) | 34.1° (target ≥ 30°); Jacobian determinant never changes sign (no toggle) |
| Rod force | 91 N per N·m of wrist torque; ~121 N at the continuous flexion torque, ~243 N at the peak |
| Servo travel | 1773° = 4.9 turns over the whole crank range (HLS multi-turn window ±7 turns) |
| Idler (sensor) travel | 332° over the whole crank range (< 360: absolute) |
| Crank rod-end misalignment / rod tilt in the palm fork | 10.1° (rod end allows 13°) / 41° (taken by the swivel) |
| Crank radius / axles (right, left) | r = 29.05 mm; y = +2.96 / −1.60, z = −69.98 / −67.35 (unchanged) |
| Palm rod-end point B (right; left = mirror x) | (29.88, 12.58, 3.78) |
| Rod length, ball centre to ball centre (right, left) | 74.05 / 65.33 mm |
| Servo / idler layout | both trains in front of the crank axles (y < −4). Right: idler (−21.4, −63.5), servo shaft (−26.0, −81.9), case hanging down (z −99…−76); left: idler (−24.1, −78.8), servo shaft (−28.6, −60.4), case up (z −66…−43). Servo cases x −4.3…23.2 (right; left mirrored) |
| Forearm top (frame + front cover) | **79.6 wide × 87.0 deep**; frame bottom at **z −110.0** (was −125.5), top deck z −36…−32; from the frame bottom to the palm base face 125.0 mm |
| Interface to the hand-servo bay | plate 5 thick, bundle opening **36 × 36** (r 3), 4 × M3 inserts at x ±28, y −25 / +36 |
| Sheath funnel below the comb (comb top z −76) | kept free, square half width 8 at z −80, 14 at −106, 16.6 at the frame bottom (−110), 27 at −126 (continues in the bay); frame cut back 1 mm outside it; nearest drive part 6.5 mm away (right servo tabs) |
| Sheaths | 32 PTFE 1 × 2, free length 81 mm, smallest bend radius 16.8 mm (flex +52 / dev −32); bundle envelope in the ring ±10.1 × ±13.7 (opening ±11 × ±19) |
| Gear tooth stress (Lewis, S45C) | rated: ≤ 94 MPa; at the 50 % torque limit: ≤ 188 MPa (15 T idler pinion); at stall 376 MPa (hence the limit) |
| Printed mass | 191.6 g if printed solid (frame 127.4 g); less with infill |

## Drive choice (HLS3606M, 2026-12-07)

The STS3215 (0.98 N·m rated) needed 2.5:1. The HLS3606M is 6.7 × weaker (0.147 N·m rated), so the old crank
geometry (`DRIVE`, kept: it sets the cardan, gimbals and palm interface) needs G × η ≥ 1.3 / (0.147 × 0.561) ≈ 15.8
for 1.3 N·m of continuous flexion.

| Option | Flex continuous (≥ 1.3 N·m) | Notes |
|---|---|---|
| One spur stage | — | 16:1 needs a 190+ T gear (r ≥ 48 mm at m0.5): does not fit |
| Worm (40:1, steel/bronze) | ~1.2 (η ~0.4) | self-locking (holds the wrist unpowered), but slow (~17°/s), wears, and the worm's axial thrust (~150 N) would load the micro servo's shaft; would need its own bearings |
| GT2 belt first stage | same as spur | a 4:1 belt needs a ~60 T pulley (dia 38); tensioner, stretch |
| Two spur stages 12:60 × 15:48 = 16 | 1.24 | just misses the target once gear losses are counted |
| **Two spur stages 12:64 × 15:48 = 17.07 (chosen)** | **1.33** | stiff, backdrivable, ~74°/s no-load flexion; catalogue steel gears except the horn pinion; the 15:48 stage keeps the idler < 1 turn over the crank range, so it carries the absolute sensor |

**Where things sit (x, right side).** The crank gear and the idler's 15 T pinion share the old gear plane
(x 16.3–22.3). The 64 T stage-1 gear sits **outboard of the crank arm** (x 30–35), in front of the crank axle
where neither the crank arm nor the crank-end rod end ever goes; the servo's horn and horn pinion reach it from
the inside (servo case x −4.3…23.2, straddling the middle). The two servo cases overlap in x, so they sit at
different heights in front of the sheath bundle (right one low, left one high). The idler and servo positions
(`IDLER_PSI`, `SERVO_THETA`, `SERVO_ALPHA`) come from a grid search that kept every part ≥ 1 mm from the crank
sweep, the deck, the bundle and the sheath column and traded the front wall against the frame bottom:

| Lowest allowed part | Front of the parts (y) | Frame bottom |
|---|---|---|
| −97 (crank sweep limit) | −45.7 | −103.5 (forearm top 6 mm deeper than before) |
| **−104 (chosen)** | **−40.6** | **−110.0** (depth 87.0, as before) |
| −110 | −35.7 | −116.5 |

**First gear on the horn.** No catalogue gear fits the HLS micro spline (25 T / dia 4.95) or the horn's PCD 12, and a
small pinion has no room for the horn's bolt circle. So the horn pinion is one custom steel part: a dia 17 × 3
flange that sits on the aluminium horn (a dia 7.1 recess centres it on the horn hub) with 4 × M2 × 5 countersunk
screws into 4 of the horn's 8 M2 threads, and 12 T m0.5 teeth (6 wide, profile shift +0.3 against undercut; the
64 T gets −0.3 so the centre distance stays 19.0) on top. It is a turned + hobbed (or wire-EDM) part: order it
from a gear shop or a CNC service. The pinion overhangs the servo's own output bearing, like the hand's spools
do (tooth force ~210 N at stall, ~105 N at the torque limit).

## Parts (BOM)

Printed (PA-CF = PA12-CF or PA6-CF; PETG works for a first test except for the cranks):

| Part | Qty | Material | Print orientation | Mass (solid) |
|---|---|---|---|---|
| `wrist_ring` | 1 | PA-CF | flat, z up (pin bores along the layers) | 7 g |
| `palm_flange` | 1 | PA-CF | palm face down | 10 g |
| `dev_lug_B`, `dev_lug_F` | 2 | PA-CF | on the outer y face | 6 g each |
| `crank_R`, `crank_L` | 2 | PA-CF | arm face down, axis vertical | 5 g each |
| `swivel_R`, `swivel_L` | 2 | PA-CF | a cheek on the bed | 1 g each |
| `clamp_plate_1…6`, `clamp_lid` | 7 | PETG | flat, grooves up | 4 g total |
| `forearm_frame` | 1 | PETG | on its back face | 145 g |
| `front_cover` | 1 | PETG | flat | 23 g |

Bought:

| Qty | Part | Where |
|---|---|---|
| 2 | Feetech HLS3606M + its aluminium horn (dia 18, 8 × M2 on PCD 12) | Feetech (sponsor) |
| 2 | **Horn pinion** (custom): steel C45, m0.5 12 T, x = +0.3, face 6, on a dia 17 × 3 flange, 4 × dia 2.2 countersunk on PCD 12, recess dia 7.1 × 2.6 | gear shop / CNC service |
| 8 | M2 × 5 DIN 7991 countersunk (horn pinion to horn) | |
| 2 | Spur gear m0.5 64 T, face 5, S45C, bore 5 + set screw, x = −0.3 (e.g. MISUMI GEAKB0.5-64-5-B-5 (verify)) | MISUMI |
| 2 | Spur gear m0.8 15 T, face 6, S45C, bore 5 + set screw (e.g. MISUMI GEAKB0.8-15-6-B-5 (verify)) | MISUMI |
| 2 | Spur gear m0.8 48 T, face 6, S45C, bore 16 H7 + 3 × M3 on PCD 22 (MISUMI GEAKB0.8-48-6 configured (verify)) + 3 × M3 × 8 thread-forming | MISUMI |
| 2 | Idler shaft dia 5 h6 × 30 with two flats (e.g. MISUMI PSFJ5-30 + wrench flats (verify)); Loctite 638 on both gear bores | MISUMI |
| 2 + 2 | 685ZZ (5 × 11 × 5) in the drive plates; MR105ZZ (5 × 10 × 4) in the side walls (idler shafts) | |
| 2 | Diametric magnet dia 6 × 2 N35 (glued on the idler shaft end; the AS5600 kit magnet is 6 × 2.5 (verify)) | |
| 2 | Angle sensor board, MT6701 (QFN, 14 bit) or AS5600 (SOIC-8, 12 bit), ≤ 9 × 14 mm, 2 × dia 2 holes on one long edge + 2 × M2 × 6 self-tapping | custom / module (verify size) |
| 8 + 8 | M2 × 6 ISO 7380 (servo tabs) into M2 × 3 heat-set inserts (hole 3.2) | Ruthex |
| 4 | 624ZZ (4 × 13 × 5) | cardan pins |
| 4 | MR105ZZ (5 × 10 × 4) | crank hubs (one in the spigot, one in the arm hub) |
| 2 | 684ZZ (4 × 9 × 4) | gimbal swivels |
| 4 | ISO 8734 dowel 4 × 10 | cardan pins |
| 2 | ISO 8734 dowel 5 × 28 | crank axles |
| 2 | ISO 8734 dowel 4 × 12 | swivel stubs |
| 4 | ISO 8734 dowel 2 × 6 | hard-stop pins |
| 4 | Aurora AM-M3T rod end (M3 male, PTFE lined) | Timken/Aurora |
| 2 | M3 F-F steel hex standoff 5.5 AF, length to suit (see `rod_length` in the summary) + 4 × M3 jam nuts ISO 4035 | |
| 2 + 2 | M3 × 12 ISO 7380 + 1.5 mm M3 spacer + washer (crank rod ends, into M3 × 4 inserts); M3 × 16 + nyloc (palm rod ends) + 4 washers M3 | |
| 4 | M3 × 8 (palm to flange) into M3 × 4 short heat-set inserts | |
| 2 | M3 × 6 set screws (clamp squeeze) in M3 inserts | |
| 6 | M3 × 10 (dev lugs to the top deck: 4 back, 2 front) into M3 × 5.7 inserts | |
| 4 + 4 | M3 inserts + M3 × 8 (front cover; frame to the hand-servo bay) | |
| 4 | M3 × 4 × 0.5 shim washers (cardan lugs) | |
| 32 | PTFE 1 × 2 mm tube, cut to the q = 0 path + 7 mm | |

## Print settings

0.2 mm layers, 6 perimeters (2.4 mm walls), 40 % gyroid. PA-CF dried before printing. Holes: bearing seats are
printed at nominal − 0.1 (press, `PRESS`), slide fits + 0.25 (`CLEAR_SLIDE`); print a test ring first and tune
`PRESS`. Heat-set inserts (Ruthex style) at 4.0 mm. Orientation per part is in the table above: in every part the
pin and bearing loads run **in** the layer plane, never pulling layers apart.

## Assembly and tensioning order

1. Press the 624s into the ring, the MR105s into the cranks, the 684s into the flange ears; heat-set all inserts.
2. Cardan on the bench: ring between the two dev lugs (shim washers), press the 4 × 10 dev pins through the lugs into
   the bearings; then the palm flange over the ring, press the flex pins. Press the 2 × 6 stop pins into the ring
   (they ride in the slots of the lugs). The joint should move freely and stop at ±52 / −32 + 22.
3. Bolt the dev lugs onto the frame's top deck from below.
4. Servos (before the cranks and idlers, front cover off): set both to their centre (2048) with the Feetech tool,
   fit the horn (M2.3 screw), then bolt the horn pinion to the horn (4 × M2 × 5 countersunk, Loctite 243). Slide
   each servo in from the front through the open slot in its drive plate until its tabs sit on the two pads,
   4 × M2 × 6 into the inserts (short arm of a 1.5 mm key). Right servo first (the left one sits in front of it).
5. Idlers: press the 685ZZ into the drive plate and the MR105ZZ into the side wall; slide the idler shaft in from
   the outside through the MR105, the 64 T gear (meshing with the horn pinion), the 15 T pinion and into the 685;
   set screws on the flats + Loctite 638. Glue the magnet on the shaft's inner end (centred, diametric axis any
   way), screw the sensor board onto its two posts (chip facing the magnet, 1 mm gap).
   Cranks: bolt the 48 T gears to the crank hubs (spigot in the gear bore), place each crank next to its drive
   plate with the arm at `phi0`, mesh with the 15 T, push the 5 × 28 axle through the side wall, the hub bearings
   and into the drive plate.
6. Rods: screw rod ends + jam nuts into the standoffs, set each to `rod_length` (± 0.2 mm, calipers between ball
   centres), clamp the crank end to the outer face of the crank arm (M3 × 12, 1.5 mm spacer between arm and rod end) and the palm end into the swivel (M3 × 16).
   Swivel stubs into the 684s.
7. Sheaths: thread the 32 tubes through the comb (bottom up) and the flange's floor holes, lay each row into its
   clamp plate from the −y side, close with the lid, squeeze with the two set screws (just snug: the tubes must not
   flatten). Cut each tube at its length (summary: `free_length_q0` + 7 mm slack).
8. Bolt the palm to the flange (4 × M3 × 8 from inside the palm), front cover on, frame onto the lower forearm.
9. Calibrate: set the HLS to multi-turn mode and the torque limit to 50 %. Move to flex 0 / dev 0 in small steps,
   record the servo multi-turn counts **and both idler sensor angles**; then check that the soft limits stay 2°
   inside the hard stops. The sensor angle at the mid pose is stored per side (firmware config).

## Checks (all in code)

- `uv run pytest hardware/cad/tests/test_wrist.py` (numpy, seconds): interface numbers equal the palm's, the servo
  numbers come from `forearm/params.py`, torque targets (continuous at rated, peak at the torque limit, gear losses
  included), transmission ≥ 30° and no toggle, rod-end limits, servo travel inside the multi-turn window, idler
  travel < 345° (absolute sensor), packaging (`train_gaps`: gears vs crank sweep, deck, front, bottom, servo
  cases vs crank gear / each other / sheath column, sensor boards), gear tooth stress (< 100 MPa rated,
  < 200 MPa at the limit), wrist speed, sheath bend R ≥ 15 mm and the bundle inside the ring, rotation order,
  rods/gimbals clear of the fixed parts (min 1.66 mm, ring) and the bundle ≥ 0.5 mm from every drive part.
- `wrist.py` (CAD, OCC booleans): all parts valid; interference of every moving part against every other part and
  the palm chassis (`palm/out/palm_chassis.step`) at 15 poses (flex −52/−25/0/25/52 × dev −32/0/+22): **all clear**.
  Intended contacts are listed in `IGNORE` (crank–gear, both gear meshes, rod-end threads in the rods). The
  servo (real HLS3606M solid from `forearm/parts.py`), horn, horn pinion, idler gears and sensor boards are checked
  like every other part (servo tabs sit on their pads: touching, 0 mm³).
  Every part reaching below the comb is also checked against the sheath funnel solid (`funnel_solid`).
- Hard stops: 2° inside each stop the stop pins touch nothing; 2° past it they hit the slot end (0.77 mm³): all four OK.
- Sanity: the check finds 253 mm³ when the ring is pushed 3 mm into a lug, and nothing in place.
- Sheath gaps to the drive parts (numpy boxes): ≥ 1.7 mm (sensor board / crank boss closest).

## Interface notes for the palm

- The palm's interface numbers (W, base face, 4 × M3 flange bolts, bundle window, clamp top, cell pitch) are read
  from `hardware/cad/palm/params.py`; the test fails if they drift.
- The ring has small notches at its inner y-ends where the palm heel passes at flex ±52 (cut from the palm chassis
  STEP when `wrist.py` runs). If the palm heel changes, re-run `wrist.py`.
- The top deck has pockets under each palm gimbal (cut by the flange ear + swivel over the whole range).

## Open points

- Not printed or tested yet: tune `PRESS` on a test ring; check the PTFE friction and the tendon length change
  with real sheaths.
- **Horn pinion is a custom part** (no catalogue gear fits the HLS micro spline / horn). Until it exists, a first
  test can use a brass m0.5 pinion soldered into a turned brass flange; keep the 50 % torque limit.
- **Torque limit 50 % is required** (firmware): at full stall the 15 T idler pinion reaches 376 MPa (Lewis) and the
  idler 685ZZ ~460 N (static rating ~0.28 kN (verify)). At the limit: 188 MPa / ~230 N. Use induction-hardened
  pinions if available.
- HLS3606M output-shaft side load: the horn pinion is overhung (~105 N tooth force at the torque limit). Feetech does not
  publish a radial rating (verify with Feetech); the hand's spools load the same servos similarly.
- Sensor boards sit 0.6 mm (x) from the other side's servo case where they overlap in y-z: measure the real board +
  chip height before printing (MT6701 QFN assumed; an AS5600 SOIC is 0.55 mm taller: then use 1.0 → 0.5 mm gap or
  a thinner board).
- Servo cables and the two sensor cables are not routed yet (down past the drive plates to the hand-servo bay).
- Crank rod-end misalignment 10.1° of 13°: small margin; check the real AM-M3T.
- The CAD interference check runs at 15 poses; between them the numpy model (21 × 11 poses) covers the drive.
- The hand-servo bay below (z < −110) is in `../forearm/` (4 × M3 at x ±28, y −25/+36; opening 36 × 36; the sheath
  fan (`FUNNEL`) continues there).
- Gear catalogue numbers marked (verify) are from memory; check MISUMI's configurator (teeth range, bore, hub).
