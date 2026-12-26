# Wildcard forearm: 12 architectures, one clear negative, one part worth stealing (2026-12-23)

**Answer: no new forearm layout here beats the existing ones.** The best newcomer, "Interlock", has the shortest strand turn
but **cannot be built as routed**: 28 of its 32 strands have a guide that hits something. Build on `../straight` instead.
What is worth taking is a spool: the **face-tooth spool** (2.3 mm shorter, radius 7.0 instead of 10.5 above the horn plate).
Nothing here is printed or measured. Marks: [C] computed or checked in CAD, [E] estimate by hand, [G] guess.

## 1. The architectures
Section x length (wrist centre to bottom), mm. "Turn" = flexor strand, spool to comb, comb included.

| # | Idea | Section x length | Turn | Verdict |
|---|---|---|---|---|
| 1 | Existing bay `../../forearm` | 73.9 x 86.2 x 251 | ~190 deg | baseline, tubes |
| 2 | Existing box `../../forearm_outside` | 83.7 x 94 x 274 | ~130-150 deg (fan only) | baseline, tubes |
| 3 | `../straight` (other agent) | 73.9 x 78.8 x 244 [C] | 86 deg mean, all strands [C] | **best complete layout** |
| 4 | **Interlock**: servos plug through one central deck, alternately turned | 69.6 x 83.6 x 260 [C] | 55 deg mean, 116 max [C] | best turn, guides have no room |
| 5 | Interlock with 3 columns + 4 servos at the elbow | ~66 x 71-80 x 276-282 [E] | 50-99 deg [C] | longer, side L never became feasible |
| 6 | Pinecone: every servo tilted so its spool aims at its comb cell | ~86 wide [E] | ~0 | only 10-12 of 16 spools can see the comb past the wrist servos |
| 7 | Spools in the core, motors outside | ~80 x 66 x 300 [E] | low | long; the core is blocked for the lower strands |
| 8 | Sunflower: servo shafts along the arm | not laid out | +90 deg each | every strand needs an idler; two spool heights |
| 9 | Pinwheel, 4 servos per tier | 71 x 71 x ~265 [E] | not computed | the wrist modules block the side servos' strands |
| 10 | Saddle: servos beside the wrist modules | not laid out | 26-40 deg [E] | room for one per side, no length saved |
| 11 | Chevron stacks, lower spools inside upper ones | not laid out | ~0 for the first 5 | the next chevron is blocked by cases |
| 12 | Spring-return extensors, about 20 strands | not laid out | - | costs ~25 % of the flexor pull, loses active extension [E] |

**Lesson:** the wrist servos that lie inward under the wrist set the limit, not the forearm. Between z -130 and -102 they
leave the strands only narrow windows. Moving those two servos would help every layout.

## 2. Interlock, filled-in scorecard
| | |
|---|---|
| Section, length | bay 69.6 x 83.6, neck 82.6 x 83.6; 260 mm [C] |
| Turn, flexor / extensor / all | mean 55 / 59 / 57, max 116 / 121 / 121 deg [C] |
| Pull at the comb, all strands | mean 93 %, worst 85 % at mu 0.075; mean 86 %, worst 73 % at mu 0.15 [C]. Goal was 92 % |
| Stretch at 88 N | up to 1.7 mm for the 80-168 mm in the forearm (stiffness of the line guessed) |
| Fingertip force, free speed | not computed: same servo and spool as today, so only the friction differs |
| Swap a servo or spool | meant to be: cover off, straight out sideways. **Fails today**, pins and neck are in the way [C] |
| Tension with covers on | yes, 16 key holes (drawn) |
| Parts | 4 printed + 32 spool parts; 62 pins + 53 eyelets, no idler bearings |
| Weakest part at 118 N | pin socket 34 MPa in plastic, pin 175 MPa [E]; other parts not calculated |
| Airflow, printability, screwdriver access | slots drawn only; not checked |

**Why it fails** (`check.py`, `conflicts.py`):
- 29 of 62 pins run through another strand: a pin to the outer strand plane must cross the inner plane.
- Many pins also cut a hub or horn. 38 of 53 eyelets overlap another eyelet, 7 sit on another strand.
- The router only kept room for a guide in the strand's own plane. That was my modelling error; it found routes that look good.
- The deck, neck and servos also clash with each other. Those are drawing errors I did not fix, because the guides decide.

`out/assembly.step` and `out/parts/study_*.step` show this **study, clashes included. Do not print them.**

## 3. Face-tooth spool (`tooth_spool/spool.py`)
The ratchet cup is gone. 60 saw teeth, 0.5 mm high, sit on the two flanges that already face each other. Loosen the centre
screw, turn the same key, tighten. Same horn, pins, screw, tip bearing and knot anchors.

| | Today | Face teeth |
|---|---|---|
| Top above the servo | 22.7 | **20.4** |
| Radius above the horn plate | 10.5 | **7.0** |
| Extensor groove height | 16.8 | 14.2 |
| Step per click (strand) | **0.35** | 0.52 |

Checked in CAD: valid single solids; 0 overlap when seated and when lifted 0.6 mm and turned; blocked in the pull direction.
At stall the tooth faces carry 10 MPa if 12 of 60 teeth share the load [G]; one tooth alone would see 118 MPa and break.
In a two-sided layout such as `../straight` it should save 4.6 mm of depth (73.9 -> ~69.3) [E]. **Not laid out:** the extensor
pins, rods and covers there must move with the groove.

**Open problems**
1. The clicks are coarser, and the teeth may print badly (0.5 mm high, 0.73 mm wide at the rim). Print one first.
2. Only the centre screw keeps the teeth together. If it loosens, the joint can slip; the old pawls held by themselves.
3. The tensioner has teeth below and a hat above, so one side needs support.

**Next step:** print one spool and load it to 118 N. If it holds, move the extensor plane in `../straight`.

## Files
`params.py`, `route.py` (router), `plates.py` (only two eyelet plates allowed), `cad.py`, `check.py`, `conflicts.py`, `pic.py`,
`asm.py`; results in `out/` (`views.png`, `tooth_spool.png`, `checks.json`, `conflicts.json`, `spool_checks.json`); early
versions in `study/`. Run: `uv run --no-project --python 3.12 --with cadquery --with numpy --with scipy python -B <file>`
(`pic.py` and `tooth_spool/render2.py` also need vtk).
