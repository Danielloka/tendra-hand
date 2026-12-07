# Ratchet spool test set (forearm, 2026-12-07)

The first print of the forearm spool (hub + tensioner, see `hardware/cad/forearm/README.md`). It tests the fit and the
ratchet clicks **without a servo**. The test stand stands in for the HLS3606M horn. Made by
`hardware/cad/forearm/print_spools.py`, and every file is already oriented for printing.

| File | Qty | Orientation | What |
|---|---|---|---|
| `spool_test_plate.3mf` | – | ready | all of the below on one plate (open in Bambu Studio) |
| `hub.stl` | 2 | plate down | flexor groove, 30-tooth ratchet cup, post |
| `tensioner_pt10.stl` | 1 | hex down | pawl arms 1.0 mm (softer clicks) |
| `tensioner_pt12.stl` | 1 | hex down | pawl arms 1.2 mm (**design value**) |
| `tensioner_pt14.stl` | 1 | hex down | pawl arms 1.4 mm (stiffer clicks, holds more) |
| `test_stand.stl` | 1 | flat | fake horn (boss Ø6.9, 4 printed pins Ø1.9) + M2.5 pilot + tie block with holes H (hub) and T (tensioner) |

## Print (PLA, 0.4 nozzle)

- Layer height **0.12 mm** (fine teeth and pawls), 4 walls, **100 % infill** for the hubs and tensioners, 20 % for the stand.
- **No supports**, no brim. The flanges overhang the grooves by about 2 mm, the same as a printed pulley flange. Keep the part cooling fan on.
- PLA is fine for this fit test. For the real hand use PETG: PLA pawls creep and can crack under constant load.

## Test

Bought parts: 1 × **M2.5 × 20** screw (any head, self-tapping into the stand), **0.4 mm** braided line.

1. Push a hub onto the stand: its recess goes over the boss, and its 4 holes over the pins.
2. Tie a strand through the hub's groove anchor (thread it through the small tunnel and knot it in the pocket).
   Then tie a strand through the tensioner's anchor the same way.
3. Slide the tensioner over the post, pawls down into the cup. Screw it down with the M2.5 screw. Stop when the
   screw meets the post: the tensioner must still turn freely.
4. Turn the tensioner the way of the **arrow on the hex** (anticlockwise seen from above). It should click every
   4°. The other way it must not turn.
5. Wind each strand a turn onto its groove, then lead both to the tie block: hub strand → the **H** hole, tensioner
   strand → the **T** hole, on the side where the strands stay on their grooves. Knot them behind the block.
6. Tighten the loop with a 12 mm socket or spanner on the hex. Check:
   - Does the loop stay tight? Pull the strand hard by hand.
   - Are the clicks clear?
   - Does anything rub (tensioner on the hub flange, strand on a flange edge)?
   - Is the tensioner easy to turn with the spanner?
   Try all three pawl variants.

Report back: which pawl variant you liked, whether the hub was loose or tight on the boss and pins, and how the
tensioner turned on the post. Those numbers (`PAWL_T`, `CLEAR_TURN`, fits) then go into `params.py` before the 16
PETG sets are printed.
