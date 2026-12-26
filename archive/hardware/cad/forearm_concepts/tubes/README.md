# Box forearm with the tubes up the middle (2026-12-23)

The owner's box (`../../forearm_outside`, spools outside, a tube stop at every spool, flat screwed walls) with one change: the
tubes run up the free lane **between** the two spool columns instead of round the outside. **CAD only: nothing printed or
measured, not independently reviewed.**

| | Old box | This | How found |
|---|---|---|---|
| Section | 83.7 x 94.0 mm | **73.9 x 78.8 mm** (26 % less area, as wide as the wrist) | CAD |
| Wrist centre to end | 274 mm | **262 mm** with the 18 mm fan base, 244 without | CAD |
| Tube bend per tendon | mean 130, worst 151 deg | **mean 72, worst 100 deg** | `paths.py` |
| Pull that reaches the wrist, mu 0.15 | 71 % | **83 %** (worst 77 %) | capstan formula, friction assumed |
| Same, mu 0.075 | 84 % | **91 %** (worst 88 %) | same |
| Tightest tube bend | R 20.2 | R 12.1 (tighter: a wear risk) | `paths.py` |
| Collisions | | 0 in 9,911 pairs, wrist motors included | `check.py clash P`, `N` |
| Service: spools off, servos out, plates off, screwdriver access | | 0 problems in 60,856 tests | `check.py service P`, `N` |

**What holds the tubes** (third version, 2026-12-23; owner: tapered holes that grip the tube ends, simple square rooms, easy to print)

A tendon only pushes sideways on its tube where the tube **bends**. Each tube turns towards the wrist in two short zones, about 7 mm tall, at z -125 and z -72. The 45 mm between them needs nothing.
- **Funnel hole** at every spool (`funnel` in `cad.py`, picture `out/tapered_hole.png`): mouth 2.9 mm wide, narrowing to 2.15 over 2.5 mm, then 2.15 -> 1.75 over 5 mm.
  A 2.0 tube slides in and jams about 3 mm before the bottom. Then a 1.2 mm hole, 1.5 mm long: the tendon passes, the tube can't. An open slot leads the tendon to the spool.
  The paths were re-solved so that every tube is straight for at least 5.5 mm there (`STRAIGHT` in `solve.py`). Solid plastic all round the grip in all 32 holes (`ring.py`; collision checks
  can't see missing plastic, and 10 holes had little or none in the first try); the mouth (not the grip) is open on one side in some holes. The inner tray's blocks sink into pockets in the face wall.
- **Two flat trays per face**, back to back, meeting at x 26: `tray` (inner tubes, 5.9 cm3) and `lane` (outer tubes, 14.2 cm3). Each has one open room where its 8 tubes lie loose. The only
  curves left are the corners the tubes bend round (R 12 to 25) and the ramp at the top (R 15). 4 x M2 x 12 hold both.
- `face`: plain rounded steps in its top edge carry the inner tubes' lower bend.
- `guide`, one for both faces, 2.3 cm3: the upper bend. Front and back push it in opposite directions. 2 x M2 into the transition's roof.
- No lid any more: the outer tray's walls end 0.45 mm behind the cover, so the cover keeps the tubes in.
- Cover without the 12 driver holes for the wall screws (owner, 2026-12-24): the cover comes off first anyway, and the 4 bottom holes broke through its edge.
- **Clean-up (owner, 2026-12-23: remove thin flaps, the screw ear looked weak):** the trays are now built from one 2D outline each. Leftovers of the other tray (0.5 mm flakes), the fins between
  the ramp's grooves and the prongs at the holes are gone; walls under 0.85 mm are removed, except right round a hole. The screw ears are solid blocks: outer tray 8 mm thick instead of 2.6, 3.4 mm under the screw head instead of 1.2.
  Outer tray 14.2 cm3, inner 6.1.
- **Bend walls:** where a tube turns sideways next to a spool, its wall was only 0.3 to 0.8 mm. The paths were re-solved (`BENDW` in `solve.py`): now 0.8 to 2 mm or more (`bendwall.py`).

**Printing** (0.2 nozzle; calculated, nothing printed): trays on their flat back with the room up, guide on its wide side, no supports: overhangs 85 to 120 mm2 per tray (roofs of the small holes and screw heads), guide 10. `mesh_fix.py` closes the STL files (`transition.stl` still has one 0.0004 mm wide gap that it cannot close; slicers normally repair it).
Print `out/parts/tube_fit_test.stl` first (`fit_test.py`): five tapers, narrow end 1.60 / 1.70 / 1.75 (design) / 1.80 / 1.90 mm marked with 1 to 5 notches; put the best one in `SEAT` in `cad.py`.
A few corners up to 0.5 mm2 are thinner than 0.38 mm; the slicer may skip them (`thin.py`, `over.py`, `spike.py`).

**Load at the face's edge**: up to 370 N inward per face at the 75 % cap with all 8 servos pulling: about 17 MPa by a simple beam estimate, no FEA.

**Soft tubes.** Every bend rests on solid plastic and the tendon keeps the straight parts straight, so inside the forearm a tube only feels the friction drag (worst about 20 N at mu 0.15).
**Beyond the forearm this is not solved:** if the same tube runs free across the wrist, the full pull (88 N) squeezes it, about 7.5 mm per 100 mm.

**Service.** Tension: covers on, 16 numbered key holes with arrows (from `../straight`). Spool: cover off (4 screws), centre screw, pull; no tube is
in the way. Tendon: cover off, push it through its tube, knot at the spool. Servo: as in `../straight`.
Both trays: this face's 8 spools off, 4 screws, then out 4.65 mm (tight: 4.6 to 4.7), down 6.6 mm, out.

**Motor cables** (`wires.py`; owner's measurements: flat 5 x 2 mm, 150 mm). Each leaves its outlet on edge, folds sideways, runs down beside the
rail (4 layers, 1.7 mm apart) and leaves through the window at the bottom of the side wall: 8 per side, 16 in all. About 48 to 147 mm hangs outside for the
splitters. 0 collisions in 13,824 pairs, also while a face comes off. The window had to grow from 14 to 28.4 mm wide (`side()` here): the rail
behind it fills the middle 8 mm, so the cables could not get out. **`../straight` still has the narrow window.**
Plug size (8.5 x 5 x 9), wire colours and their order are guesses; the folds are tight (about R 1.4), so check them on a real cable.

**Open problems**
1. Friction of the braid in PTFE at R 12 to 25 and 88 N is assumed. Bench test before printing the whole forearm.
2. Conduit across the wrist and palm (above).
3. The grip is untested: print the fit test, then one pair of trays and the guide.
4. The stops are small (1.5 mm shoulder): shear about 8 MPa at 88 N by hand calculation (`strength.py`), no FEA; the wedge also pushes the hole open sideways, not calculated.
5. The guide's holes run together at its bottom, so threading a tube may need a look from below.
6. Airflow not calculated.

**Run** (`uv run --no-project --python 3.12 --with cadquery --with numpy --with scipy --with numba --with shapely --with matplotlib python <file>`):
`solve.py P|N A|B SEED SECS` (4 runs) -> `paths.py` -> `cad.py NAME ...` -> `check.py clash|service P|N` -> `export_tubes.py`; `wires.py check|export`; `pic.py` for `out/views.png`.
Unchanged parts (spine, beam, bottom cap, fan base, transition, tab block) are read from `../straight/out/parts`.

**Fusion:** project "Tendra Forearm V3", design "Tendra Forearm - solid trays (no flaps)" (newest). The code is the source.
