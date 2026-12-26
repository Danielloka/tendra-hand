# Forearm concept: take-down cartridges (2026-12-23)

Status: concept CAD, computed only. Nothing printed, nothing measured. Not a decision.

![closed](out/closed.png) ![covers off](out/open_covers.png) ![opened like a book](out/open_book.png)

(The light grey block on top is the existing wrist, shown for context. In the "book" picture the cap and covers are off.)

## The idea
The brief was slide-in trays. First principles changed it: a tendon loop is only complete with its finger attached, so
**a tray cannot be tensioned on the bench**, and a tray that slides out of the elbow end needs ~170 mm of spare line on every
strand. What does work: all 16 strands of a cartridge pass through the wrist comb, which is almost a point. So the
cartridge can **swing out about the comb like a book page, tendons still attached**.

- **Two cartridges of 8** (back and palm). The servo cases interleave in 12.5 mm slabs, so the two halves separate freely.
- **Tilted servos.** Every servo leans 10 deg, so its spool faces the wrist and the strand leaves without rubbing its
  groove. The tilt also lets neighbouring tabs overlap: row pitch 28 mm instead of 32.3, saving 13 mm of length.
- **Bare strands, no PTFE, no idlers.** Each strand turns only in short bent 18G steel eyelets (the thumb guides' stock).
- **Wedge seat (25 deg).** Two M3 screws hold a cartridge on the neck. Slide it 3 mm outward and it also rises 1.4 mm,
  so the loops go slack; push it back and the old tension returns.

## Scorecard
| | Value | How found |
|---|---|---|
| Section | about 80 x 81 mm rounded (nominal 78.8 x 80) | CAD |
| Length, wrist centre -> end | 253.5 mm to the frame, **267.5 mm** with the cap (fan inside) | CAD |
| Strand turn, spool to comb entry | mean **40.8**, max 91.4 deg (`index_pip_ext`) | computed |
| Efficiency to the comb, mu 0.075 | mean **0.948**, min 0.887; flexors mean 0.964 | computed, mu sourced |
| Efficiency to the comb, mu 0.15 | mean **0.900**, min 0.787; flexors mean 0.930, min 0.894 | computed, mu assumed |
| Strand stretch at 88 N | 0.5 to 1.06 mm (forearm part; EA 14 kN from report 03) | computed |
| Fingertip force, index / middle | about 6.7 N peak, 2.2 N for 1 minute | scaled from the brief's 5 N at 0.7; not simulated |
| Free speed, knuckle | 476 deg/s at 111 rpm, no load | computed |
| Swap a tendon | 7 steps, about 5 min | guess |
| Swap a spool | 6 steps, about 6 min | guess |
| Swap a servo | 9 steps, about 15 min | guess |
| Tension with covers on? | Yes: 16 key holes, the key clears all of them | CAD check |
| Printed parts | 6 large + 12 spacer bars (+ 32 existing spool parts) | CAD |
| Screws | 20 x M3 (4 neck, 4 cartridge, 8 cover, 4 cap), 40 x M2 x 12 tab, 4 x M3 fan | count |
| Bought parts | 83 steel eyelets, 16 MR128ZZ, 16 M3 inserts in the rails and neck, 40 mm fan | count |
| Weakest printed part at 118 N | one strand: guide post 18 MPa. All 16 at stall at once: neck flange ~33 MPa, neck columns 21 MPa | beam formulas, not FEA |
| Airflow | fan in the cap -> row gaps -> side slots and wrist gap | **not calculated**; the exhaust slots are small |

The efficiency stops at the comb entry. Wrist and palm conduits come on top (report 03 budgets 80 deg there).

**Against the existing designs:** the bay's fan alone turns ~103 deg in PTFE (about 0.75 at mu 0.15, soft tubes on top), and
the box delivers ~0.68. This concept is better on force, stiffness and service. It is **not shorter**: 253.5 against
251 mm for the bay without its fan. The section is wider and less deep than the bay (73.9 x 86.2).

## Layouts tried (`run_layout.py`, 2 pins + optional lane pin per strand, annealed)
| Layout | mean turn | eff. at 0.15 | verdict |
|---|---|---|---|
| Tilt 8 deg, all rows | 43.6 | 0.893 | |
| Tilt 12/9/7/6 by row | 41.7 | 0.898 | the tip-bearing cover cannot slide onto four angles |
| Tabs end to end (pitch 32.3) | 43.6 | 0.894 | 13 mm longer, no gain |
| 12 mm further from the wrist | 40.6 | 0.901 | 12 mm longer for nothing |
| **Tilt 10 deg, all rows** | **40.8** | **0.900** | **built** |
| Cases across, as in the box | 46 to 48 (lower bound only) | | worse; no room to tilt |

The limit is the **wrist modules**: the outer strands of the lower rows must go round their corners. Moving the bay does not help.

## Service
**Tension:** key in the hat, screwdriver down its bore, a quarter turn loose, click, tighten. Covers stay on.

**Tendon (old one intact):** 1 cover off (4 screws). 2 Loosen the lock screw, lift the tensioner off its ratchet. 3 Unhook
the knot. 4 Tie the new line to the old. 5 Pull it through the eyelets and the hand. 6 Knot in the keyhole, 3 dead turns.
7 Click tight, cover on. A broken tendon must be pushed through 2 to 4 closed eyelets: slower.

**Spool:** 1 cover off. 2 Lock screw out. 3 Tensioner off. 4 Unhook both strands. 5 Hub off its 4 pins, new hub on.
6 Hook, wind, tension, cover on.

**Servo:** 1 cap off. 2 Cover off. 3 Two M3 out, slide the cartridge 3 mm out, swing it open. 4 Spool and horn off.
5 Four tab screws from the inside (two are shared with the neighbour). 6 Unplug, pull the servo inward. 7 New servo in.
8 Spool on, cartridge back on its wedge. 9 Re-tension that joint only.

**First build:** servos, spools, eyelets and 16 strands go on at the table, then the strand ends go through the comb.

## Checks (`run.sh`; logs in `out/`)
- All printed parts are valid single solids.
- Closed: two overlaps left. A comb eyelet touches the forearm top (0.06 mm3), and `index_mcp_abd_ext` touches the horn of
  servo 08 (0.02 mm3), so that strand needs a small move. Spool parts against their own servo were skipped, and
  eyelets were tested only against the wrist.
- Swing-out, each cartridge, 9 poses to 60 deg: no contact with the neck, wrist or other cartridge. Horns, cables and
  strands were not in this check.
- Slack on the way out: every loop has at least 0.4 mm from 5 to 60 deg. Do not slide more than 3 mm before turning: at 9.5 mm
  one loop would tighten by 1.2 mm.
- The clash check was repeated on the final parts (after the side vents moved 1 mm): the same two overlaps.
- Covers slide off along the spool axes (3 positions to 12 mm): no contact.
- Tab screws: straight driver access from inside, no frame in the way.

## Open problems
1. **83 closed eyelets.** Many small parts, and the friction of braid on bent steel tube is unknown. This is the worst weakness.
2. **Four extensors turn 82 to 91 deg** (`index_pip`, `little_mcp_flex`, `index_mcp_abd`, `index_mcp_flex`; about 0.79 to 0.81 at
   mu 0.15). Extension needs less force, but the turns still add hysteresis.
3. The two frames differ (guide posts), so they are not one spare part.
4. The covers carry the tip bearings: never run at high force with a cover off.
5. Slack strands can jump off a spool while a cartridge is open. A slack keeper is needed.
6. The wedge pushes a fully loaded cartridge outward. Its two M3 screws must take that.
7. The comb must be able to seat stiff conduits; today it is made for sliding PTFE tubes.
8. Strand force is unchanged. This saves losses; it does not close the gap to 45 N at the fingertip.
9. Strands pass 0.2 mm from some parts and leave the groove at up to 5.8 deg (about 5 is free).
10. Cables are not modelled, and the large parts total about 340 cm3, which is heavy.

## Next
1. Bench: one strand through a bent 18G eyelet at 20 and 40 deg with 9 kg; compare with a polished pin.
2. Print one quarter (2 servos, one overlapping tab pair, wedge seat) and try the swing with two real loops.
3. Replace lane eyelets with open, polished pins so a line drops in from outside.
4. FEA of the neck and comb plate, then remove mass.

## Files
`strings.py` layout solver, `run_layout.py` variants, `swing.py` slack, `cad.py` parts, `check.py` checks, assembly and pictures,
`scorecard.py` numbers. `out/parts/*.step` and `out/assembly.step` are in the V1 world frame (`spacer_bar` is local, STL files
are in the wrist frame).

**Fusion:** project "Tendra Forearm V3", designs "Tendra Forearm - cartridge (closed)" and "(opened)" (30 deg, covers and cap hidden).
`fusion_data.py` writes the placements they were built from. The code is the source: a change in Fusion does not come back by itself.
