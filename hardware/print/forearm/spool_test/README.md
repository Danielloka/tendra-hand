# Ratchet spool test set (forearm, 2026-12-07; v2 2026-12-10; v3 2026-12-11)

The forearm spool (hub + tensioner, see `hardware/cad/forearm/README.md`). It tests the fit and the
ratchet clicks **without a servo**. **v2 (2026-12-10):** spool radius 5 mm (was 6.5) and the newest spool's details
(like `../../v0/ratchet_spool/`): a hat on the tensioner that goes over the post top, one screw through it (no washer),
anchor tunnels 0.9 mm under the groove floor. **v3 (2026-12-11):** the hat is taller (Ø 7.95 × 4.3, the screw head sinks
into it): it is the journal of the spool's tip bearing (MR128ZZ in the side cover), and `tip_boss_test.stl` tests that fit. The ratchet is unchanged (Ø 21, 30 teeth). **v4 (2026-12-22):** 4 key slots instead of the 12 mm hex, open keyhole anchors, a printed tension key, the shorter boss of the 2.5 mm cover; hub and tensioner must be from the same version (the post is 2 mm shorter. **v5 (2026-12-26):** the keyhole anchors are replaced by a hole through the core with the knot on the other side; fits v4 parts; the hub's 4 pin holes go through to the groove, 4.0 deep (were 3.1; no screw may stick out into the groove), same outside size; later that day the tendon hole went from Ø0.8 to Ø1.0 and the knot pocket from 1.5 to 1.7). The test stand stands in for the HLS3606M horn. Made by
`hardware/cad/forearm/print_spools.py`, and every file is already oriented for printing.

| File | Qty | Orientation | What |
|---|---|---|---|
| `spool_test_plate.3mf` | – | ready | all of the below on one plate (open in Bambu Studio) |
| `hub.stl` | 2 | plate down | flexor groove (r 5), 30-tooth ratchet cup, post (Ø 4.6, Ø 1.8 pilot for the M2 lock screw) |
| `tensioner_pt10.stl` | 1 | hat down | pawl arms 1.0 mm (softer clicks) |
| `tensioner_pt12.stl` | 1 | hat down | pawl arms 1.2 mm (**design value**) |
| `tensioner_pt14.stl` | 1 | hat down | pawl arms 1.4 mm (stiffer clicks, holds more) |
| `tip_boss_test.stl` | 1 | plate down | a 24 × 24 piece of side cover with one bearing boss (pocket Ø 12.05 for an MR128ZZ) |
| `tension_key.stl` | 1 | handle down, no supports, 4 walls, 100 % infill | the hollow tensioning key (new 2026-12-26: Ø32 handle, 33.7 tall, looser lugs); the lock screw stays in and the screwdriver goes down its bore |
| `pin_print.stl` | 6 | thin end down | the 4 drive pins (M2 × 6 set screws) printed, 2 spares: Ø1.5 × 2.5 into the horn's M2 holes, Ø1.85 × 3.5 into the hub |
| `test_stand.stl` | 1 | flat | fake horn (boss Ø6.9, 4 printed pins Ø1.9) + Ø1.7 screw pilot + tie block with holes H (hub) and T (tensioner) |

## Print (PLA, 0.4 nozzle)

- Layer height **0.12 mm** (fine teeth and pawls), 4 walls, **100 % infill** for the hubs and tensioners, 20 % for the stand.
- **Tensioners:** 5 mm brim, and supports from the bed under the flange (the slotted hat is a small foot); none on the hat's side, it is the bearing journal. The rest: no supports, no brim. The flanges overhang the grooves by about 2 mm, the same as a printed pulley flange. Keep the part cooling fan on.
- PLA is fine for this fit test. For the real hand use PETG: PLA pawls creep and can crack under constant load.

## Test

Lock screw: 1 × **M2 × 8** pan head self-tapping screw. On a real servo horn: 4 drive pins, printed (`pin_print`) or M2 × 6 set screws. Bought parts: **0.4 mm** braided line,
1 × **MR128ZZ** bearing (8 × 12 × 3.5).

1. Push a hub onto the stand: its recess goes over the boss, and its 4 holes over the pins.
2. Thread a strand into the hub's hole at the round mouth, knot it (double overhand or figure 8) at the square pocket,
   pull it back until the knot sits in the pocket, and wind 3 turns. Do the same on the tensioner. Is the Ø1.0 hole
   open enough to thread? (If not, clear it with a 1.0 drill.) Pull hard: does the knot hold?
3. Slide the tensioner over the post, pawls down into the cup: its hat goes over the post top. Screw the M2 × 8
   through the hat into the post. Snug locks the tensioner; a quarter turn looser and it can be ratcheted.
4. Turn the tensioner the way of the **arrow on the hat** (anticlockwise seen from above). It should click every
   4° (0.35 mm of strand). The other way it must not turn.
5. Wind each strand a turn onto its groove, then lead both to the tie block: hub strand → the **H** hole, tensioner
   strand → the **T** hole, on the side where the strands stay on their grooves. Knot them behind the block.
6. Tighten the loop with `tension_key` in the hat's 4 slots (also through the test boss, as with the side cover on). Check:
   - Does the loop stay tight? Pull the strand hard by hand.
   - Are the clicks clear?
   - Does anything rub (tensioner on the hub flange, strand on a flange edge)?
   - Is the tensioner easy to turn with the key?
   Try all three pawl variants.
7. Press the MR128ZZ into the test boss (flat face down on the table, push until it stops on the shoulder). Then slide
   the boss over the hat, as the side cover will. Check: does the bearing go in firmly (not loose, not cracking the
   boss)? Does the hat slide in without play and the spool still turn freely? If the hat is tight, sand it lightly.

Report back: which pawl variant you liked, how the bearing and the hat fit, whether the hub was loose or tight on the boss and pins, and how the
tensioner turned on the post. Those numbers (`PAWL_T`, `CLEAR_TURN`, fits) then go into `params.py` before the 16
PETG sets are printed.
