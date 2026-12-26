# Tendra Hand palm (CadQuery, 2026-12-03, slimmed 2026-12-04)

A new palm for the V1 fingers. All 32 tendon strands run in sheaths from the forearm, through a hollow
2-DOF wrist, into the palm, and **stop right under each finger** at the knuckle plate (where the square holes
were). The design is code CAD in **CadQuery**: every size is a named number in [`params.py`](params.py), so
you can change it and rebuild. Only flat faces, straight lines, simple arcs and chamfers are used (nothing
organic), so it also stays easy to edit after importing the STEP into Fusion.

## Layout (V1 world frame, mm)

| | Value | Why |
|---|---|---|
| Wrist centre → middle knuckle (MCP) | **95** (owner, 2026-12-03) | human proportion; V1 was ~128 with a wrist |
| Wrist centre | (-27.5, 26.25, -12.0) | under the middle finger, middle of the palm thickness |
| Palm base face | z +3 (15 above the wrist centre) | 30 mm wrist gap, as in the wrist study |
| Palm | 87 wide at the knuckles (little side trimmed to 1.5 mm past its post), 58 at the wrist, 26 thick | V1 finger seats kept exactly |
| Chassis | 26.4 cm³ PETG (~34 g solid) incl. the thumb housing, cover 4 cm³ | was 32 cm³ on 2026-12-03; V1's solid palm block was 149 cm³ |
| Thumb base | bearings built into the palm (2 × 6700ZZ, 10 × 15 × 4); one printed base part (3.7 cm³, was 4.1) | no separate mount, flange or bolts |

## Parts

- **`palm_chassis`** (PETG): palm wall, side walls, wrist base, and the **knuckle row**: the four posts (ears
  with the pin notch, measured on the V1 palm, and the knuckle plate) joined by a bar, flat in each gap,
  1.5 mm below the lower of the two plates (the finger bases still clear it when they abduct). On the thumb
  side the palm ends in one flat **thenar facet** (the plane of the housing top), so there are no thin slivers
  round the thumb base. The **thenar housing** is one prism along the thumb's rotation axis: an octagon (21 mm
  across flats) round the bearing bore and a tail behind it that holds the two `cmc_rot` idlers, plus two
  stop posts. Print it lying on its palm face (open back up). Print a bearing test ring first and tune `BEAR_FIT`.
- **`thumb_base`** (PETG, `thumb_base.py`): the part that spins (`cmc_rot`): a Ø10 sleeve in the bearings,
  the rotation drum (strand radius 7, two grooves, crimp pockets, Ø16 flanges) and the yoke whose cheeks carry
  the `cmc_flex` pins of the thumb. The lower bearing's inner race is pressed on the sleeve and the PTFE neck
  eyelet (Ø4 × 1.2) is pressed into its end: no cap and no screws.
- **`palm_cover`** (PETG, 2 mm): the dorsal cover, 4 × M2 × 6 self-tapping screws into bosses on the walls.
  Take it off to fit or replace a sheath, or to reach the wrist screws.
- Hardware: 32 × PTFE 1 × 2 mm sheaths (PEEK 1 × 2 fits the same bores), 8 × 18G stainless hypotube guides
  (bent R 5) for the thumb's 6 axial strands, 2 × 6700ZZ, 2 × MR63ZZ idlers (3 × 6 × 2.5) on Ø3 × 10 dowels,
  2 × Ø3 steel pins (`cmc_flex`), 4 × M3 × 8 into the inserts in the wrist flange (from inside, through the base).

## Sheath sockets (owner's spec, 2026-12-04)

Each of a finger's six sheaths has its own **stepped hole** in the knuckle post: a **Ø2.0 bore** (6 deep, with a
0.5 mm lead-in chamfer at the mouth) takes the 1 × 2 sheath, a **flat shoulder** stops it, and a **Ø1.1 hole**
lets only the bare strand through. The shoulder is the lower 1.5 mm of the 3 mm knuckle plate; above it one clean opening runs from ear to
ear (1.5 mm deep), so the strands can fan into the finger base. The six holes are centred between the ears.
Putting the stop inside the plate keeps the sheaths 2.5 mm longer below it, which the little finger's ribbon
needs for its R ≥ 15 bends. The sheath pushes on the shoulder with the strand tension (≤ ~45 N on a 5 mm spool):
a 2.0 / 1.1 ring is 2.2 mm², about 20 MPa, well under PETG's ~50 MPa.
Bores sit at 2.8 mm (across the finger) × 2.6 mm (front to back), so there is a 0.8 / 0.6 mm wall between
neighbours; along Y the pitch stays the clamp's 2.6, so each finger's sheaths still run as a ribbon.
`HOLE_ALLOW` (0.1) is added to both diameters when they are cut, because FDM holes print ~0.1 small; set it to 0
for resin or SLS. Test with one post first: the sheath should slide in by hand and stop hard.

## Mounting on the wrist

The palm sits on the wrist's palm flange (only the two flex-lug tops of the flange are solid plate under the
palm) with **4 × M3 × 8** through the base into heat-set inserts in the lug tops, at (±23.4, ±8) from the wrist
centre (cable wrist, 2026-12-11; y ±8 keeps the thumb-side keys clear of the thumb's steel guides). Every screw is driven **from the open back** (cover off) with a **2.5 mm ball-end hex
key**, leaving below the knuckle posts (directions in `BOLT_ACCESS`, tilt 0 or 17°). The palm keeps a free seat
for each head and a channel for the key that stops where the key leaves the palm. **Order: screw the empty palm
on first, then fit the sheaths** (some key paths cross where sheaths run). The test
`test_wrist_screws_can_be_driven_from_the_open_back` checks every path. (A first version let one channel run on
into the ring finger's post and cut a hole in it; the channel length is now computed, not fixed.)

## How the tendons run

1. **Under each finger: one socket pocket** with its six sheath ends packed in a 2 × 3 grid at 2.6 mm pitch.
   A 1 mm shoulder is the tube stop; six Ø1.2 holes take the bare strands up through the knuckle plate. The
   2 × 2 pass-through strands (`pip`, `mcp_flex`) sit under the finger base's on-axis slit, the `mcp_abd` pair
   under its abd slot.
2. **Through the palm: a ribbon per finger.** The six sheaths are parallel curves of one tube-bender path
   (straight – arc – straight – arc – straight). A tube offset by δ along the bend gets radius R − δ on the first
   arc and R + δ on the second, so the ribbon keeps its pitch. Each finger uses the largest radius that fits
   (index 22–27, middle 77–83, ring 18–22, little 15.1–19 mm; PTFE minimum 15).
3. **At the wrist: a flat 9 × 4 bundle** (2.6 pitch; since 2026-12-11, for the cable wrist: flat = less sheath
   length change in flexion). Each finger fills one 2 × 3 block in the front three rows (little, ring, middle,
   index from −X); the thumb takes column 8 and the back row (`THUMB_ASSIGN`, exhaustive search `routing.py
   --thumb`: no PTFE run may turn back upward; worst gap +0.18 mm). The sheath clamp sits in the wrist's palm
   flange (top 9.5 mm above the wrist centre). The palm keeps out of the wrist's ring and dev lugs (`HEEL_ZONES`).
4. **Thumb:** the 6 strands of the thumb's other joints come down the rotation axis (through the PTFE eyelet in
   the base) and reach their cells in bent steel guides (no room for a PTFE bend: the same finding as the V2
   study). The 2 **`cmc_rot` strands come in from the back**: each leaves the drum on the back side, runs in an
   open-top slot to a small ball-bearing idler (MR63ZZ) in the housing's tail, turns 95° down toward the wrist and
   goes on in a PTFE sheath like the fingers (in a stepped hole like the finger sockets). Because the strand leaves the drum tangentially, its length changes exactly by
   7 mm × angle, so turning the thumb never pulls on another joint.

The block layout was chosen by trying every assignment (`routing.py --choose`) and the drop heights by
`routing.py --drops`; the result is fixed in `params.py` (`BLOCK_MAP`, `RIBBON_DROP`).

## Checks (all in code)

| Check | Result |
|---|---|
| PTFE bend radius | ≥ 15.1 mm (rule ≥ 15) |
| Tube clearance | 0 clashes; 6 pairs touch by ≤ 0.43 mm (accepted: static sheaths deflect ≤ 0.25 mm) |
| Finger sheaths vs the thumb housing and the `cmc_rot` idlers/strands | ≥ 0.8 mm |
| Thumb base over its range (−31…110°) vs the palm | 0 mm³; hard stops meet 2° past each limit (sanity: 437 mm³ when pushed 3 mm in) |
| Thumb above the base (V2 parts), cmc_rot × cmc_flex (20 poses) | 0 mm³ (sanity: 340 mm³ when pushed 15 mm into the palm) |
| Wrist (V2 cardan) flex ±50 × dev −30…+20 (15 poses), palm vs ring and forearm base | 0 mm³ (sanity: ring contact at flex 70, past the 52° stops) |
| Thumb opposition with V1's fingers (V2 kinematics, `task_oppose`) | every pad 0.4–2.0 mm / 6–41°, tip pinch 0 / 0 (same as V2) |

`uv run pytest hardware/cad/tests/test_palm_routing.py` checks the routing rules every run;
`check_thumb_base.py` runs the CAD checks of the thumb base (after `palm.py`).

## Copy with the thumb seated in the palm (2026-12-06)

`build_seat.py` writes a second palm to `out_seat/` and does not change `params.py`. The rotation axis
comes straight out of the palm at 45°, the CMC centre is (5, 10, 38) mm, and the thumb side of the
outline grows to a thenar lip at x = 19. The two rotation strands run in steel guides. Open
`out_seat/palm_chassis.step` in Fusion.

## Run

```
uv run python hardware/cad/palm/routing.py      # routes + checks (8 s), writes out/routes.json
uv run --no-project --with cadquery --with numpy --with shapely python hardware/cad/palm/palm.py   # ~1.5 min
```

Outputs in `out/`: `palm_chassis.step/.stl`, `palm_cover.step/.stl`, `thumb_base.step/.stl`,
`palm_assembly.step` (with the sheaths, guides, bearings, idlers and the thumb base, for viewing; git-ignored),
`routes.json`, `palm_summary.json`, `thumb_base_checks.json`.
Open a STEP in Fusion with File → Open (or Upload into a project).

## Customising

Change numbers in `params.py`, then re-run both commands and `uv run pytest hardware/cad/tests/test_palm_routing.py`.
Most useful knobs: `WRIST_TO_MIDDLE_MCP`, `OUTLINE_XZ` (palm outline seen from the palm side), `BACK_Y` /
`BACK_SLOPE_Z` (thickness and back slope), `WALL`, `COVER_T`, `COVER_SCREWS`, `THENAR_HOUSING`, `THENAR_TAIL`,
`BEAR_FIT`, `ROT_DIR_BETA` / `ROT_IDLER` / `ROT_WRAP_DEG` (where the rotation strands go), `CELL_PITCH`,
`SOCKETS`, `R_MIN_PTFE`. If you move a finger or the wrist, run `routing.py --choose` again.

## Cover with room for the fingertip hub (2026-12-24)

`palm.py --hub-cover` (~30 s) writes `palm_cover_hub.step/.stl`: the same cover, but its flat back goes on over a **40 × 18 mm board** at
x −63…−23, z 14.4…32.4 (`HUB_BOARD`), 8.1 mm deep, 1.3 mm above the nearest tendon tube. It is no higher than the back of the hand.
The palm and all four screws stay the same: the screw at (−56, 36) sits in a small well in the pod's edge. The board has no holder yet.
What the hub is: `hardware/electronics/hand_wiring/README.md`.

## Open points

- **The cover overlaps the palm by 65 mm³ (found 2026-12-24, not fixed):** at the screw bosses (−70.3, 28), (−56, 36) and (8.2, 40) and the
  back of the little post (z 36–40). The bosses are flat on top, the cover slopes, so it can't sit flush there. File the bosses to the
  slope, or trim them in `build()` before the next palm print.

- The thumb above the base (metacarpal, phalanges) is still the V2 study's, and `thumb_base.py` imports the
  study's `cad/thumb.py` for the base frame, cheeks, pins and strand bores. Next: port that into this repo.
- Bearings pressed into a printed palm: print a test ring and tune `BEAR_FIT`; a drop of retaining compound
  holds the outer races. The base comes apart only by pressing the sleeve out of the lower bearing.
- **Wrist parts** (cardan, palm flange with the sheath clamp, forearm) are in `hardware/cad/wrist/`; this palm only
  provides the interface (base face, 4 × M3, bundle window, heel keep-out). The flange reads the screw positions
  from `params.FLANGE_BOLTS`, so rebuild the wrist after changing them.
- The thumb's yoke is still 26.5 mm wide: that is set by the V2 metacarpal hub (r 9.5) between the cheeks. A
  slimmer yoke needs the thumb itself redone (next step).
- `cmc_rot` idler: MR63ZZ, strand radius ~3.25 = 6.5 × a 0.5 mm Dyneema strand (fine for UHMWPE, but watch for wear).
- The finger sockets assume the V1 finger base's slit (x ±3.1, y 18.6–21.4) and abd slot; check against the base
  when the fingers are rebuilt. The V1 index is 7.5 mm closer to the middle finger than in V2 (it still works).
- Friction: thumb guides turn 124–176° (axial strands, steel). The `cmc_rot` strands now run on a ball-bearing
  idler (95°) and PTFE, much better than before.
  Measure μ on the bench; an idler on the axial strands is the fallback.
- Not modelled yet: TPU palm pad, sheath clamp comb, cable path for future sensors.
