# Tendra Hand forearm: hand-servo bay (CadQuery, 2026-12-07)

The forearm carries the **16 hand servos** (Feetech **HLS3606M**, sponsored by Feetech) with one ratchet
spool each, and since 2026-12-11 the **2 wrist servos** (17/18) with a plain drum each. 32 tendon strands leave the spools, slide up over 2 mm aluminium rods into their own PTFE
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
| Servos | 16 × HLS3606M + 2 wrist HLS3606M (17/18, slots `AW` / `BW`: one more right slot per column, 12.5 mm under the lowest left servo) | owner, 2026-12-07 / 2026-12-11 (cable wrist); stall 0.588 N·m, rated 0.147 N·m |
| Wrist drums | plain two-groove drum, r 3.5, no ratchet (`parts.wrist_drum`); grooves at the hand spool's heights, so the lanes line up | a ratchet needs r ≥ ~4.75; the wrist strands are tensioned at the wrist's dead-end screws. Each strand goes through a 0.8 mm anchor hole and ends in a stopper knot (triple overhand, tail melted) in a Ø2.2 × 1.5 pocket (`KNOT_POCKET`) |
| Spool radius | **5 mm** (strand centre; 6.5 until 2026-12-10) | owner: the newest spool design, more pull; same ratio as V1's 5 mm spool in the router/sim. Strand force **118 N at stall, 29 N rated** |
| Torque cap | **~75 % of stall** with 0.4 mm line | keeps the knotted line at safety factor 2 (`uv run python -m tendra.tendon`) |
| Bay section | 77.9 × 82.4 mm (owner accepted 74.7 × 77.2, 2026-12-07; +0.8 for the hat, +2.4 for the tip bearings, +5.2 for the wrist sheath row) | one case length + two spools wide; two columns deep |
| Bay height | 130 mm (incl. both plates; 117 before the wrist servos) | 4 levels per side + the wrist pair, left and right interleaved every 12.5 mm |
| Forearm length | wrist centre → bottom plate **260 mm** (280 before the wrist got 20 mm shorter, 2026-12-13) | human ~260; fan 62 + transition + bay 130 + wrist frame (to z −68) |
| Sheath fan | 62 mm tall (was 80): R 20 arc low, straight, R ≈ 40 arc high; ≤ 51.5° tilt; 36 sheaths (32 hand + 4 wrist) | same total wrap (friction) as the old 80 mm S; the gentle top stays inside the wrist's funnel |
| Ratchet | 30 teeth × 3 staggered pawls = 4° steps = 0.35 mm of strand | fine re-tensioning |
| Turning rods | 32 × 2 mm aluminium, 6 mm long, 90° wrap | owner, 2026-12-10: simpler than 32 bearings. ~27 % extra pull on the spool side (μ ≈ 0.15, estimate) |
| Ventilation | intake ~620 mm² (bottom grille), exhaust ~3800 mm² (high; side covers 1143 around the bearing bosses), 155 mm chimney | passive for idle/light use, 40 mm fan for long hard grips (see below) |

## How it works (for a learner)

**Two interleaved columns.** The 16 servos stand in two columns (A at +Y, B at −Y), 4 levels × 2 sides each.
A left servo has its shaft pointing to −X (spool on the little-finger side), a right servo to +X (thumb side).
Left and right alternate every 12.5 mm in height, so their 12 mm wide cases slide past each other: the bay is
only one case length wide plus the two spool stacks. The spools of the two columns sit 2 mm apart in the
middle; the cases point outward. All spools face out under the side covers: take a cover off and every
tensioner is in reach.

**The spool (after the ORCA hand's tensioner; newest version 2026-12-10).** Each servo carries:
1. its stock horn, with 4 steel M2 set screws in 4 of its 8 holes standing up as **drive pins**;
2. the **hub** (printed), keyed on those pins: it holds the first strand groove (r 5) and a **ratchet cup** with
   30 saw teeth inside;
3. the **tensioner** (printed): it turns on the hub's post, holds the second strand groove, and has 3 spiral
   **flexure pawls** that click into the cup's teeth (each pawl offset by 1/3 tooth, so there is a click every 4°).
   On top of its 12 mm hex sits a **hat** (Ø 8, 4.3 tall) that goes over the top of the post;
4. one long M2.3 screw goes through the hat's roof and the post into the servo shaft. No washer: the hat's roof
   rests on the post top, and the screw head sinks into the hat. Screw snug = the hub is clamped to the horn and
   the tensioner is locked by friction;
5. the **tip bearing** (owner, 2026-12-11): an MR128ZZ (8 × 12 × 3.5) pressed into a boss on the inside of the
   side cover. When the cover goes on, each bearing slides over its hat, so the spool is held at **both ends**
   (servo shaft + cover) instead of hanging off the servo shaft. Without it, the extensor's pull 14.3 mm out bends
   the HLS output shaft with up to 1.7 N·m at full stall; now the tip bearing takes ~74 % of the extensor's
   pull (~43 % of the flexor's) and the shaft barely bends. The strands pull across the shaft, so the load
   lies in the cover's own plane, where a 2 mm plate is stiff. The hats locate the cover; 6 × M2.5 clamp it.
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
for B), slides 90° over a fixed **2 mm aluminium rod** (6 mm long, pressed into the ladder walls on both sides of
its 2.4 mm lane slot) and enters its sheath right above it. The sheath sits on a 1.5 mm shoulder in a **stop
shelf** (Ø1.1 strand hole below, Ø2.0 seat above, **6 mm deep** since 2026-12-11 so the tube is held firmly; the two
highest shelves meet the lane plate and hold 2 mm). On top, every tube is guided **6 mm** too: the 3 mm lane plate
plus a 3 mm pad over each group of 4 holes (snug Ø2.1, each hole along its own tube's path). Every strand has its own lane: an x column (one slot per groove)
and a y row (lower levels further out, so lower sheaths pass outside the upper rods). The rod holes go through
all three walls of a ladder, so every rod is pushed in from outside (side cover off) with a 2 mm pin punch.

*Rod vs. bearing (trade-off):* a rod is simpler, smaller (the bay got 4 mm shorter) and has no balls to fail, but
the strand **slides**: with μ ≈ 0.15 (UHMWPE braid on aluminium, estimate: measure it) the spool side pulls
e^(μ·π/2) ≈ 1.27× what reaches the sheath, and the friction adds some hysteresis. At stall the rod carries
√2 × 118 = 166 N; as a simply supported beam over the slot that is ~180 MPa of bending, under 6061-T6's ~275 MPa
yield (fine at the 75 % torque cap: ~135 MPa). Aluminium is soft, so braid can wear a groove into it over many
cycles: use a polished rod, and if a groove shows, switch to 2 mm silver steel or stainless (same holes).

**Ventilation (2026-12-10).** 16 servos in a closed box get warm: idle ≈ 2–3 W in total, a long hard grip
10–30 W (HLS3606M rated 0.35 A at 6 V ≈ 2 W per servo, all heat while it holds). The bay is a **chimney**: cool
air comes in through the **grille in the bottom plate**, spreads in the ~5 mm plenum under the lowest servos,
rises past the cases, horns and spools, and leaves high up through slots in **both side covers** (top 30 %),
**both front walls**, and the **lane plate** into the transition, whose **side walls** are slotted too. There
are no vents low on the sides on purpose: a fan pushing in at the bottom then has to drive its air through the
whole bay instead of straight back out. Slots are 2 mm wide (fingers and screws stay out).
- **Now (passive):** the inlet (~620 mm²) limits it: ~3 W carried away at a 15 K rise by the chimney alone, plus
  what the shell itself loses. Fine for idle and normal use.
- **Later (fan):** a **40 × 40 × 10 mm 5 V fan** (e.g. Noctua NF-A4x10 5V) screws under the bottom plate with
  4 × M3 × 14 self-tapping fan screws (32 mm pitch, pilots in the plate) and blows in; its cable goes through
  the 4 × 3 slot beside it. ~2 L/s through the bay takes 30 W away at a ~12 K rise. The spine screw under the
  fan hub is counterbored so the fan sits flat. Idea for the firmware: the HLS reports its temperature over the
  bus, so the ESP32 can switch the fan (MOSFET) when any servo gets warm. Leave the grille open when the arm
  (elbow) is attached later.

**The fan is a ribbon.** Above the bay, the 32 hand sheaths must squeeze from ~72 × 75 mm into the wrist comb (9 × 4
grid, pitch 2.6), and the 4 wrist sheaths go to their bores in the wrist frame (x 15…26). `layout.py` gives every sheath **the same S-profile** (since 2026-12-11: an R 20 arc just above the lane plate, a straight
piece at 51.5°, then a gentle R ≈ 45 arc up to the comb; the old two R 51 arcs needed 80 mm, this needs 62 with the
same total bend, so the same friction), scaled to its own sideways move, so at
every height each sheath has done the same share of its move. Then two sheaths can only meet if their straight
plan-view paths do, and the joint ↔ slot assignment is chosen (full search, 8! orders × 2⁸ flips per column) to
keep those paths apart (since 2026-12-11 the wrist sheaths are fixed lanes in that search, and the two columns'
best candidates are paired): no sheath crosses another; the closest pair (ring/middle, column B) passes at 1.50 mm
centre to centre, so those 2 mm tubes press ~0.5 mm into each other at one height and flex aside (with the old 6 × 6
comb it was 1.84; each column alone still reaches 1.84, but no such order of column B clears column A). The strand inside its own tube never touches another strand.

## Parts

Printed (PETG or PA-CF; screws are self-tapping into the print unless noted):

| Part | What | Fixings |
|---|---|---|
| `spine` | bar between the two columns: all inner servo tabs | 32 × M2 × 8 (tabs); M2.5 into the plates |
| `frame_A`, `frame_B` | per column: outer tab beam, two rod ladders (slots, rod holes, stop shelves), front wall with exhaust slots | 32 × M2 × 8 (tabs); M2.5 into the plates and for the covers |
| `plate_bottom` | closes the bay at the bottom: intake grille, 40 mm fan mount, fan cable slot (4 mm thick) | 7 × M2.5 × 10 (the centre one counterbored) |
| `transition` | lane plate (floor, one hole per sheath, exhaust slots) + slotted shell around the fan + flange to the wrist | 7 × M2.5 down into the frames, 4 × M3 up into the wrist's inserts |
| `transition_cover` | closes the front window used to reach those screws | fixing not modelled yet |
| `cover_L`, `cover_R` | spool access covers with exhaust slots at the top, 8 (L) / 10 (R) bearing bosses (the spools' tip support) | 6 × M2.5 each, into the front walls' ends; MR128ZZ pressed in |
| wrist drum ×2 | on servos 17/18 (`out/parts/wrist_drum`) | the hand spool's horn pins and centre screw |

Bought: 18 × HLS3606M, 72 × M2 × 5 set screws, 18 × M2.3 × 20 (verify length: 19 mm gives 4 mm in the shaft),
36 × 2 mm aluminium rod × 6 mm (~22 cm of rod), 18 × MR128ZZ, PTFE tube 1 × 2 mm, M2/M2.5/M3 screws. Later: a 40 × 40 × 10 mm
5 V fan + 4 × M3 × 14 self-tapping fan screws.

**Assembly order:** servos onto the spine and the two frames' beams (all tab screws are still reachable), then
the 36 rods (from outside, a drop of glue if loose), horns, pins, hub, tensioner, screw (wrist servos: the drum and screw); then strands; the bottom
plate (and the fan); the transition (its screws from inside, through the front window), the transition cover and
the side covers.

## Open points (verify / next)

- Measure the real rod friction (strand over a 2 mm rod, hanging weights both ends) and replace μ 0.15.
- Measure servo temperatures in a long grip with the covers on (HLS temperature readback): passive enough, or fan?
- From the drawing, not measured: HLS horn seat height, tab hole spacing across the width (±3.25), boss Ø8, cable
  exit; M2.3 × 20 screw availability. Measure a servo before printing the spine and frames.
- Servo cables (one bus, daisy-chained): route along the outer beams (the cases' cable exit points outward).
- `transition_cover` fixing, ribs/lightening on the frames, the industrial-design skin (the owner accepted the
  75 × 77 section on 2026-12-07; a flatter 95 × 55 layout with spools on the top/bottom faces was not pursued).
- The elbow end (the bottom plate) is where the arm (OpenArm) attaches later.
- Fan sheath pairs at 1.50 mm (ring/middle): check on the print that they slide; if not, a 2.8 mm comb pitch or
  slimmer 0.8 × 1.6 tubes in the fan would clear them.
