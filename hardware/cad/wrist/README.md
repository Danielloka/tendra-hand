# Tendra Hand wrist (CadQuery, 2026-12-03)

A 2-DOF wrist for the new palm (`hardware/cad/palm/`): **flexion ±50°** (hard stops ±52°) and **deviation −30…+20°**
(stops −32/+22°), driven by two Feetech STS3215 servos in the forearm. All 32 tendon sheaths pass through the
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
**both servos share both motions**, and the full torque of both is available for flexion. Between servo and crank
is a 2.5:1 spur gear stage (20 T brass pinion on the servo spline, 50 T steel gear on the crank), because a direct
drive gives only ~0.7 N·m of continuous flexion torque and 2:1 only ~1.1 N·m (see "Drive choice").
At the palm end a rod end cannot tilt far enough (the rod swings up to ~41° sideways relative to the palm as
the hand deviates; a rod end allows 13–25°). So the palm end has a small **gimbal**: a printed fork ("swivel")
that turns on a 4 mm stub in a 684ZZ bearing about the palm's X axis, and the rod end sits in the fork on a screw
across it. Fork + rod end together are a tiny universal joint.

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
| Flexion torque (both servos, 12 V STS3215, 2.5:1) | **1.38 N·m continuous**, 4.13 N·m peak (stall) |
| Deviation torque | 3.88 N·m continuous, 11.6 N·m peak |
| Transmission angle (worst pose) | 34.1° (target ≥ 30°); Jacobian determinant never changes sign (no toggle) |
| Rod force | 91 N per N·m of wrist torque; ~125 N at rated flexion torque |
| Servo travel | 260° of the 360° (crank −46…+62°) |
| Crank rod-end misalignment / rod tilt in the palm fork | 10.1° (rod end allows 13°) / 41° (taken by the swivel) |
| Crank radius / axles (right, left) | r = 29.05 mm; y = +2.96 / −1.60, z = −69.98 / −67.35 |
| Palm rod-end point B (right; left = mirror x) | (29.88, 12.58, 3.78) |
| Rod length, ball centre to ball centre (right, left) | 74.05 / 65.33 mm |
| Servos | both at the same height, shafts along X: right one behind the sheath bundle (y +15…+40), left one in front (y −38…−13), z −119…−71 |
| Forearm top (frame + front cover) | **79.6 wide × 87.4 deep**; frame bottom at z −125.5, top deck z −36…−32; from the frame bottom to the palm base face 140.5 mm |
| Sheaths | 32 PTFE 1 × 2, free length 81 mm, smallest bend radius 16.8 mm (flex +52 / dev −32); bundle envelope in the ring ±10.1 × ±13.7 (opening ±11 × ±19) |
| Pinion tooth stress (Lewis) | 80 MPa at rated, 239 MPa at stall (brass yield ~250): limit servo torque to 70 % |
| Printed mass | 213 g if printed solid (frame 145 g); less with infill |

## Drive choice (direct vs belt vs spur)

| Option | Flex continuous (target ≥ 1.3 N·m) | Notes |
|---|---|---|
| Direct (crank on the servo horn) | ~0.74 N·m (best geometry found) | fails: the servo's 0.98 N·m rated torque is not enough with ≤ 1:1 leverage over ±52° |
| GT2 belt 2.5:1 | same as spur | needs tensioners, 2 more bearings, belt stretch adds backlash, larger |
| Spur 2:1 | ~1.13 N·m | fails the target in this package |
| **Spur 2.5:1 (chosen)** | 1.38 N·m | simplest, stiff, catalogue parts: goBILDA 2305 brass 20 T (25 T spline) + steel m0.8 50 T |

The spur stage was the simplest option that meets every target. The geometry (crank radius, axle positions,
palm attachment point B) comes from an evolution search in `kinematics.optimise` that maximises the weakest of
flex/1.3 and dev/1.0 while keeping: transmission angle ≥ 34° (target 30°), no change of sign of the Jacobian's
determinant (no toggle) anywhere in the range, crank rod-end misalignment ≤ 12°, the servos below the top deck and
out of the bundle, and every rod / gimbal ≥ 1 mm from the fixed parts (numpy boxes; the CAD check confirms).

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
| 2 | Feetech STS3215, **12 V** version (C047/C018), 30 kg·cm stall, 10 kg·cm rated | Feetech, Waveshare ST3215 |
| 2 | goBILDA 2305-0025-0020 brass servo gear, MOD 0.8, 20 T, 25 T spline | goBILDA |
| 2 | Steel spur gear m0.8, 50 T, 6 mm face, bore 16 H7 (e.g. MISUMI GEAKB0.8-50-6 configured) + 3 × M3 × 8 thread-forming | MISUMI |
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
| 8 | PA3.0 × 8 self-tapping (servo back faces) | |
| 4 + 4 | M3 inserts + M3 × 8 (front cover; frame to lower forearm) | |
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
4. Servos: set both to their centre (2048) with the Feetech tool, screw them to the back plates (PA3 × 8), press the
   20 T pinions on the splines (M3 horn screw).
5. Cranks: bolt the 50 T gears to the crank hubs (spigot in the gear bore), place each crank next to its bulkhead
   with the arm at `phi0`, push the 5 × 28 axle through the side wall, the hub bearings and into the bulkhead.
6. Rods: screw rod ends + jam nuts into the standoffs, set each to `rod_length` (± 0.2 mm, calipers between ball
   centres), clamp the crank end to the outer face of the crank arm (M3 × 12, 1.5 mm spacer between arm and rod end) and the palm end into the swivel (M3 × 16).
   Swivel stubs into the 684s.
7. Sheaths: thread the 32 tubes through the comb (bottom up) and the flange's floor holes, lay each row into its
   clamp plate from the −y side, close with the lid, squeeze with the two set screws (just snug: the tubes must not
   flatten). Cut each tube at its length (summary: `free_length_q0` + 7 mm slack).
8. Bolt the palm to the flange (4 × M3 × 8 from inside the palm), front cover on, frame onto the lower forearm.
9. Calibrate: move to flex 0 / dev 0 in small steps, record the servo counts, then check that the soft limits stay
   2° inside the hard stops. Set the servo torque limit to 70 % (protects the brass pinion at stall).

## Checks (all in code)

- `uv run pytest hardware/cad/tests/test_wrist.py` (numpy, seconds): interface numbers equal the palm's, torque targets,
  transmission ≥ 30° and no toggle, rod-end and servo travel limits, packaging, gear tooth stress, sheath bend
  R ≥ 15 mm and the bundle inside the ring, rotation order, rods/gimbals clear of the fixed parts (min 1.66 mm, ring).
- `wrist.py` (CAD, OCC booleans): all parts valid; interference of every moving part against every other part and
  the palm chassis (`palm/out/palm_chassis.step`) at 15 poses (flex −52/−25/0/25/52 × dev −32/0/+22): **all clear**.
  Intended contacts are listed in `IGNORE` (crank–gear, gear mesh, rod-end threads in the rods).
- Hard stops: 2° inside each stop the stop pins touch nothing; 2° past it they hit the slot end (0.77 mm³): all four OK.
- Sanity: the check finds 253 mm³ when the ring is pushed 3 mm into a lug, and nothing in place.
- Sheath gaps to the servos / bulkheads / lugs (numpy boxes): ≥ 2.25 mm.

## Interface notes for the palm

- The palm's interface numbers (W, base face, 4 × M3 flange bolts, bundle window, clamp top, cell pitch) are read
  from `hardware/cad/palm/params.py`; the test fails if they drift.
- The ring has small notches at its inner y-ends where the palm heel passes at flex ±52 (cut from the palm chassis
  STEP when `wrist.py` runs). If the palm heel changes, re-run `wrist.py`.
- The top deck has pockets under each palm gimbal (cut by the flange ear + swivel over the whole range).

## Open points

- Not printed or tested yet: tune `PRESS` on a test ring; check the PTFE friction and the tendon length change
  with real sheaths.
- Forearm top grew to 79.6 × 87.4 (agreed ~76 × 81): the servos now sit front/back at the same height instead of
  stacked (the stacked layout could not clear the sheaths), and the rod ends sit outboard of the cranks with a
  1.5 mm spacer. Height is lower (frame 93.5 mm under the deck).
- Pinion at stall is near brass yield: keep the 70 % torque limit, or use a steel pinion.
- Crank rod-end misalignment 10.1° of 13°: small margin; check the real AM-M3T.
- The CAD interference check runs at 15 poses; between them the numpy model (21 × 11 poses) covers the drive.
- Lower forearm (below z −125.5, 4 × M3 at x ±28, y −25/+36) is not designed yet.
