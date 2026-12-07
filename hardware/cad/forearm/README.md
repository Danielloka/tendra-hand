# Tendra Hand forearm: hand-servo bay (CadQuery, 2026-12-07)

The forearm carries the **16 hand servos** (Feetech **HLS3606M**, sponsored by Feetech) with one ratchet
spool each. 32 tendon strands leave the spools, turn up over small ball-bearing idlers into their own PTFE
sheaths, and run as one ordered bundle up through the wrist (`../wrist/`) into the palm (`../palm/`). Everything is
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
| Servos | 16 × HLS3606M (+ 2 in the wrist) | owner, 2026-12-07; stall 0.588 N·m, rated 0.147 N·m |
| Spool radius | 6.5 mm (strand centre) | owner: between ORCA-size and a big drum. Strand force 90 N at stall, 23 N rated |
| Bay section | 74.7 × 77.2 mm (owner accepted, 2026-12-07) | one case length + two spools wide; two columns deep |
| Bay height | 122 mm (incl. both plates) | 4 levels per side, left and right interleaved every 12.5 mm |
| Forearm length | wrist centre → bottom plate **282 mm** | human ~260; fan 80 + transition 50 + bay 122 + wrist frame |
| Sheath fan | 80 mm tall, bend radius ≥ 45 (min rule 15), ≤ 52° per arc | low Bowden friction |
| Ratchet | 30 teeth × 3 staggered pawls = 4° steps = 0.45 mm of strand | fine re-tensioning |

## How it works (for a learner)

**Two interleaved columns.** The 16 servos stand in two columns (A at +Y, B at −Y), 4 levels × 2 sides each.
A left servo has its shaft pointing to −X (spool on the little-finger side), a right servo to +X (thumb side).
Left and right alternate every 12.5 mm in height, so their 12 mm wide cases slide past each other: the bay is
only one case length wide plus the two spool stacks. The spools of the two columns sit 2 mm apart in the
middle; the cases point outward. All spools face out under the side covers: take a cover off and every
tensioner is in reach.

**The spool (after the ORCA hand's tensioner).** Each servo carries:
1. its stock horn, with 4 steel M2 set screws in 4 of its 8 holes standing up as **drive pins**;
2. the **hub** (printed), keyed on those pins: it holds the first strand groove and a **ratchet cup** with 30 saw
   teeth inside;
3. the **tensioner** (printed): it turns on the hub's post, holds the second strand groove, and has 3 spiral
   **flexure pawls** that click into the cup's teeth (each pawl offset by 1/3 tooth, so there is a click every 4°);
4. a washer and a long M2.3 screw through the middle into the servo shaft hold it all together.
Turning the tensioner's 12 mm hex with a socket winds its strand on; the pawls stop it from turning back. So
each joint's tendon loop is tightened in 0.45 mm steps without opening anything. The servo turns hub and
tensioner together; one strand winds on while the other winds off (an antagonistic pair).

**One part fits all 16 slots.** Half the slots are mirror images of the others (left vs. right, column A vs.
B). A ratchet only works one way round, so in the mirrored slots the hub strand leaves the spool at the
**bottom** instead of the top: mirror + upside down = a plain rotation, and the strand pulls every tensioner the
same way. Which of a joint's two strands (flexor or extensor) sits on the hub doesn't matter to the ratchet:
the firmware calibrates each joint's direction anyway.

**Strands never touch.** Each strand runs straight from its spool toward its column's front (+Y for A, −Y
for B), wraps 90° over an **MR63ZZ** idler (3 × 6 × 2.5 on a 3 × 6 dowel) and enters its sheath right above it.
The sheath sits on a 1.5 mm shoulder in a **stop shelf** (Ø1.1 strand hole below, Ø2.0 seat above). Every strand
has its own lane: an x column (one slot per groove) and a y row (lower levels further out, so lower sheaths pass
outside the upper idlers).

**The fan is a ribbon.** Above the bay, the 32 sheaths must squeeze from ~72 × 70 mm into the wrist comb (6 × 6
grid, pitch 2.6). `layout.py` gives every sheath **the same S-profile**, scaled to its own sideways move, so at
every height each sheath has done the same share of its move. Then two sheaths can only meet if their straight
plan-view paths do, and the joint ↔ slot assignment is chosen (full search, 8! orders × 2⁸ flips per column) to
keep those paths apart: no sheath crosses another; the closest pair passes at 1.84 mm centre to centre, so the
2 mm tubes touch lightly at one height. The strand inside its own tube never touches another strand.

## Parts

Printed (PETG or PA-CF; screws are self-tapping into the print unless noted):

| Part | What | Fixings |
|---|---|---|
| `spine` | bar between the two columns: all inner servo tabs | 32 × M2 × 8 (tabs); M2.5 into the plates |
| `frame_A`, `frame_B` | per column: outer tab beam, two idler ladders (slots, dowel holes, stop shelves), front wall | 32 × M2 × 8 (tabs); M2.5 into the plates and for the covers |
| `plate_bottom` | closes the bay at the bottom | 7 × M2.5 × 10 |
| `transition` | lane plate (floor, one hole per sheath) + shell around the fan + flange to the wrist | 7 × M2.5 down into the frames, 4 × M3 up into the wrist's inserts |
| `transition_cover` | closes the front window used to reach those screws | fixing not modelled yet |
| `cover_L`, `cover_R` | spool access covers | 4 × M2.5 each, into the front walls' ends |

Bought: 16 × HLS3606M, 64 × M2 × 5 set screws, 16 × M2.3 × 20 (verify length), 32 × MR63ZZ, 32 × 3 × 6 dowels,
PTFE tube 1 × 2 mm, M2/M2.5/M3 screws.

**Assembly order:** servos onto the spine and the two frames' beams (all tab screws are still reachable), then
horns, pins, hub, tensioner, screw; then strands; the bottom plate; the transition (its screws from inside,
through the front window), the transition cover and the side covers.

## Open points (verify / next)

- From the drawing, not measured: HLS horn seat height, tab hole spacing across the width (±3.25), boss Ø8, cable
  exit; M2.3 × 20 screw availability. Measure a servo before printing the spine and frames.
- Servo cables (one bus, daisy-chained): route along the outer beams (the cases' cable exit points outward).
- `transition_cover` fixing, ribs/lightening on the frames, the industrial-design skin (the owner accepted the
  75 × 77 section on 2026-12-07; a flatter 95 × 55 layout with spools on the top/bottom faces was not pursued).
- The elbow end (the bottom plate) is where the arm (OpenArm) attaches later.
