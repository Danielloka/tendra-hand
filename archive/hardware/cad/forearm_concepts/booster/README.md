# Booster study: more grip force from the same servos (2026-12-23)

**Answer: do not boost the strand, share it.** Route the tendons so that all three servos of a finger press the fingertip
together ("shared finger"), then let a **one-way capstan** on the bare flexor strands hold the grip. No new motor.
Computed: peak **5.8 -> 17 N** straight finger, **7.6 -> 17 N** pinch pose. One minute at the rated servo torque:
**1.9 N -> 12-17 N** (depends on a groove friction nobody has measured yet). Nothing here is built or measured.

The price: the routing is a change in the **hand** (knuckle, PIP, palm channels), not only in the forearm, and the thumb
needs the same change, or it limits every pinch at about 6 N.

## Why (first principles)
- A fingertip force needs torque in the knuckle **and** in the PIP. Today the MCP gives 5.8 N and the PIP 8.6 N, so
  boosting the knuckle alone stops at 8.5 N, whatever the booster.
- Today each strand crosses the other joints exactly on their axes, so its tension works once. In a human finger the same
  tendon flexes every joint it crosses, so its tension works two or three times. Tension is what costs heat.
- Abduction sits idle in a strong grip. Two strands on either side of the abduction axis give flexion as their **sum**
  and abduction as their **difference** (Pollen's Amazing Hand does this with rods).

| Servo (one closed loop each) | abd arm | MCP arm | PIP arm |
|---|---|---|---|
| A (was abduction) | +4 | 7 | 6 |
| B (was PIP) | -4 | 7 | 6 |
| C (MCP) | 0 | 7 | 0 |

(mm.) The matrix is invertible, so every pose is still reachable and known from the servo angles. The extensor of each loop runs
on the opposite side, so the loop keeps its length: 0.13 mm error at 15 deg abduction, -1.6 N of pretension [computed].

## Comparison (index, 75 % torque cap, 0.70 path efficiency for all)
Peak = straight / pinch 45-45-10. "1 min" = rated torque 0.147 N m, path friction against us / helping after closing.

| Option | Peak N | 1 min N (straight) | No-load deg/s MCP / PIP / fist | Verdict |
|---|---|---|---|---|
| Today | 5.8 / 7.6 | 1.9 / 4.0 | 476 / 555 / 476 | |
| (a) 2:1 pulley at the MCP | 8.5 / 8.6 | 2.8 / 5.8 | 238 / 555 / 238 | PIP becomes the limit |
| (a) 2:1 at MCP and PIP | 10.5 / 13.7 | 3.5 / 7.1 | 238 / 278 / 238 | works, half the speed, 4 pulleys per finger |
| (b) squeeze bar, 88 -> 150 N strand | about 9.9 / 13 | needs a lock | unchanged | 64-95 N push, 11-17 mm stroke, 0.3-0.65 J per strand (about 0.3-0.7 s each at 1 W), 17th servo, every idler and conduit sees 150 N, spool lock 0.75 N m |
| (c) one-way + constant drag brake | 5.8 | 5.8 | opening at half speed | burns 50 % of stall in every opening move |
| (c) ratchet, 60 teeth | 5.8 | 5.8 | unchanged | 0.52 mm steps, up to 13 N of strand per tooth, needs a release |
| (c) wrap spring, worm | 5.8 | 5.8 | | wrap spring puts play between servo and joint; a worm has no place on the HLS |
| **(c) one-way capstan** | 5.8 | 4.0-5.8 | unchanged | no play between servo and joint, releases by itself |
| (d) abduction servo geared to the MCP | 8.5 / 8.6 | 2.8 / 5.8 | 476 / 555 / 476 | abduction lost, PIP limit |
| (d) twin drive, abduction kept | 8.5 / 8.6 | 2.8 / 5.8 | 476 / 555 / 476 | good, but PIP limit |
| (e) load-sensitive or stepped spool | not computed | | | breaks the one-spool loop (report 01); a stepped spool follows position, not load |
| **(f) shared finger** | **17.1 / 17.2** | 5.7 / 11.6 | 476 / 555 / **256** | all three servos at their cap at once |
| **(f) + one-way capstan** | **17.1 / 17.2** | **11.7-17.1** | same | **winner** |
| (f) + 2:1 at the PIP | 8.8 / 13.6 | | 476 / 278 / 175 | worse: overdrives the PIP |

- Heat while holding 17 N: 2.8 W per servo at the cap, 0.31 W at rated torque.
- The capstan's own closing drag (clutch, 2 bearings, idler) is **not** in the table: guess 3-7 %.
- Same idea on the thumb: 6.2 -> 18.5 N (levers 60 / 40 / 15 mm from report 02, estimates). Routing not studied.
- Speed price: a full fist drops to 256 deg/s (90 deg in about 0.35 s); one joint alone is as fast as today.
- Squeeze bar row: strand force scaled 150/88 from today. (b) can be added later, but only with a stronger line and idlers.

## The one-way capstan ("grip keeper", `unit.py`)
The flexor strand turns 219 deg round a V-groove sheave on a one-way needle clutch (HF0612), then round a plain idler.
Closing: everything rolls. Holding: the clutch blocks and groove friction carries all but 1/G of the pull. Opening: the
servo slackens its side and the strand slips, so the finger always follows the servo.

- **Prior art, not our invention:** [In, Kang, Cho, "Capstan brake", IROS 2012](https://doi.org/10.1109/IROS.2012.6386106);
  [Gemmell et al., Yale, EMBC 2016](https://www.eng.yale.edu/grablab/pubs/Gemmell_EMBC2016.pdf). Yale **measured** 0.46 mm
  Spectra (our kind of line): mu 0.15-0.175 on sand-blasted aluminium, 0.06-0.1 on polished aluminium, steel and
  acrylic; 35 N held with 7-12 N at two turns. They also saw 10 N of grip lost at the moment of locking, and tangles from
  overlapping turns. Check patents before selling anything.
- Our difference: a V groove and less than one turn, so turns cannot overlap or walk sideways. **Assumed** gain
  G = exp(mu / sin 25 deg x wrap) = **3.9 blasted, 2.1 polished**. A braid may flatten and give less (1.8 without V effect).

| Load check | cap 88 N | stall 118 N | limit |
|---|---|---|---|
| Clutch torque | 0.46 N m | 0.61 | 1.76 (Schaeffler HF0612) |
| Idler and sheave load | 166 N | 221 N | 218 N static (NSK 623); **U623ZZ rating not checked, SNR lists 130 N** |
| V groove flank, 0.3 mm contact (guess) | 50 MPa | 66 MPa | PLA about 55: printed sheave is for tests only, final = blasted aluminium |
| Shaft and pin seats in PLA | 5-9 MPa | 6-12 MPa | fine |
| Shaft clamp torque (mu 0.2, 600 N screw, guess) | 0.72 N m | 0.72 | **small margin on 0.46-0.61** |

**Safety.** Power lost: the grip falls to G x whatever the unpowered gears hold (unknown), and it can be pulled open.
By hand: loosen one M3 clamp screw from outside and the shaft turns freely, so the lock is gone. Overload: the capstan also
multiplies a pull from outside. With the servo at its cap, a yanked finger could load the strand to about 88 x 3.9 = 340 N,
near the 356 N line and over a knot (about 178 N). **The clamp must slip first:** set it to 0.6-0.7 N m, which limits the
strand to about 180 N. Never glue or pin the shaft.

**Size (honest problem).** Bench unit 34 x 27 x 28 mm. Twelve of them do not fit in a 74 x 94 mm forearm without 70 mm or
more of length. The `compact` size (30 x 19 x 18, HF0406) would fit in about one 30-35 mm layer, but **fails**: clutch
margin 0.97 and clamp 0.24 of 0.35 N m needed. It is an envelope study, not a part to print. So start with
the routing; add the capstan only where a test shows it is needed.

## Simulation (`sim.py`, `out/sim.png`)
Torque-speed line, gear friction, encoder, line stretch, path friction, contact at 10 N/mm (hard) and 1 N/mm (soft). It treats the
finger as one joint at the MCP with 3 equal servos. Gear friction, rotor inertia, clutch lash, EA are guesses.

| | today | shared | shared + capstan |
|---|---|---|---|
| Force aimed at (hard) | 5.5 N | 16 N | 16 N |
| Contact to 90 % force, hard / soft | 0.09 / 0.10 s | 0.09 / 0.12 s | 0.09 / 0.12 s |
| Overshoot, hard / soft | 5 / 11 % | 5 / 13 % | 5 / 13 % |
| Held after the servo drops to rated torque | 4.6 N | 14.2 N | 16.0 N |
| Same, straight low-friction path (0.88), aim 20 N | | **7.2 N** | 20.0 N |
| Smallest step, same direction | sticks (> 0.5 N) | not run | 0.04 N per encoder tick |
| 0.1 N steps, mean / worst error | 0.26 / 0.51 N | not run | 0.07 / 0.31 N |
| Servo angle lost when the force reverses | 4.2 deg | not run | 7.5 deg |

- **With today's lossy tubes the friction already holds the grip, and the capstan adds little (14 -> 16 N). With the
  low-friction path the brief asks for, it adds a lot (7 -> 20 N).** The two decisions belong together.
- Weak spot: reversing. The force sticks for about half a second at 0.1 N steps until the controller has crossed the dead band.
  Needs feed-forward and the tip sensor. The model has no stick-slip, so real release may be jerkier.

## Bench rig (`rig.py`, `out/rig.png`)
Planar finger, 40 + 34.4 mm links, same r 7 / r 6 / r 5 radii, two HLS3606M, two capstan units, tip on a kitchen scale.
Servo 1 drives the shared loop (over the MCP, on to the PIP), servo 2 the MCP. No abduction: the twin drive is **not** tested.
Prediction at the cap (0.93 path, guess): servo 2 alone with the PIP pinned 7.7 N; both **14.3 N = 1.46 kg**.

- Servo 1's strands pull the other way round: **print its hub and tensioner mirrored**, or the ratchet runs free.
- CAD: all printed parts are valid single solids, no clash at rest. Stroke is free for MCP / PIP -10/0, 20/20, 45/45, 70/0, 0/90.
  At 45/70 and 70/60 the tip hits the base: limit the travel in software.
- Print check (`cad step dfm`, 0.2 nozzle, as exported): no errors on the bench unit and the rig parts, only warnings
  (thinnest wall 0.45 mm); the finger parts need supports. `rig_cheek2` (mirror image of cheek 1) was not run. The compact unit fails it.
  Print the sheave as two halves, groove side up, glued on the clutch. Lid tongues up. The base has a 26 mm bridge.
- Buy per unit: HF0612, 2 x MR106ZZ, U623ZZ, dia 6 x 28 hardened pin (6.6 + 18.6 + 3 mm stack), dia 3 pin, M3 screws. Rig: 2 x dia 5 rods, 2 x MR128ZZ.

## Test first, in this order
1. **Free holding, no new parts:** weight on an r 5 spool, power off and at 0.05 / 0.10 / 0.15 N m. Decides if a lock is needed at all.
2. **Capstan gain:** one unit, hanging weight 1 / 3 / 6 / 9 kg, luggage scale on the other side. Printed, then blasted aluminium.
   Pass: G >= 3, under 5 % drag when closing, smooth release, no line damage after 1,000 cycles.
3. **Clamp slip torque**, before any load over 5 kg. Eye protection and a catch box.
4. **Rig:** scale reading with servo 2 alone, then both. Pass: ratio >= 1.7 (predicted 1.86).
5. Then a CAD study of the real knuckle: two r 7 pulleys and a drum in about 15 mm of width, plus the crossed extensors.

## Open problems
- The knuckle layout with real finger width is **not designed**. This is the biggest risk of the whole idea.
- MCP pin load rises to about 260 N (3 x 88). Friction on the MCP pulleys is not in the 17 N.
- Firmware and sim must change from one servo per joint to a 3 x 3 matrix per finger; a slipping spool then disturbs several joints.
- Shared spools turn up to 240 deg (today 126): it fits the 360 deg range, but homing needs care.
- Stiffer grip also means a stiffer, less forgiving finger in a crash.

## Files
`model.py` (force budget), `sim.py` (time model), `unit.py` (capstan), `rig.py` (rig), `render.py` (pictures); results in `out/*.json`,
STEP in `out/parts/`. Run: `uv run --no-project --python 3.12 --with cadquery --with numpy --with scipy --with matplotlib python <file>`.
