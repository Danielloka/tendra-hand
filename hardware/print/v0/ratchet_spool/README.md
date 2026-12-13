# Small ratchet spool for the 28BYJ-48 test motor (2026-12-10)

The forearm's ratchet tensioner spool (`../../forearm/spool_test/`), scaled down to sit straight on the test
motor's shaft (Ø 5 mm, flats 3 mm apart, 4 mm into the hub), with a **smaller spool radius: 5 mm** (forearm 6.5,
old V0 spool 10). Version 2 (2026-12-10, after the owner's first look): 5 mm spool, 2 mm wider, deeper tendon
tunnels, slightly tighter motor hole, solid bottom of the post, wider screw hole, and a hat on the tensioner
that goes over the post, so one screw holds the tensioner to the hub. Made by `hardware/cad/spool_ratchet_v0.py` (`--radius` for other sizes); every file is already
oriented for printing.

| | forearm spool | this one |
|---|---|---|
| spool radius | 6.5 mm | **5 mm**: 1.3× the pull of the forearm size, 2× the old 10 mm V0 spool |
| outer diameter / height | 21 / ~15 mm | **16 / 13.5 mm** |
| hex key | 12 mm | **8 mm** |
| ratchet | 30 teeth, 4° = 0.45 mm per click | 24 teeth, 5° = **0.44 mm** per click |
| tendon per output turn | 41 mm | 31 mm |

| File | Qty | Orientation | What |
|---|---|---|---|
| `ratchet_spool_plate.3mf` | – | ready | everything below on one plate |
| `hub_f05.stl` / `hub_f15.stl` | 1 each | motor side down | double-D bore +0.05 / +0.15 mm, flexor groove, 24-tooth cup, post (bottom 1 mm solid, then a Ø1.8 screw pilot) |
| `tensioner_pt08/10/12.stl` | 1 each | hat down | pawl arms 0.8 / **1.0 (design)** / 1.2 mm; hat on top (1.5 mm tall, Ø7.4, goes over the top 0.7 mm of the post, 0.8 mm roof with a Ø1.8 hole like the post's, tightening arrow) |

Tendon tunnels: the middle of each tunnel is 0.9 mm below the groove floor (it was at the surface), so the thin
skin over it no longer breaks.

## Print (0.4 nozzle)

0.12 mm layers, 4 walls, 100 % infill, no supports. PLA for the fit test, PETG for real use.

## Bought parts

**M2 × 6** self-tapping screw (pan head), 0.4 mm braided line. No washer. (M2 × 8 is too long: it bottoms out.)

## Test

1. Push both hubs onto the shaft; keep the one that grips without wobble (a drop of glue if both are loose).
2. Tie the flexor strand through the hub's anchor (thread the small tunnel, knot it in the pocket); tie the
   extensor strand through the tensioner's anchor.
3. Tensioner over the post, pawls down into the cup: its hat goes over the post top. Screw through the hat into
   the post. Snug locks it; a little looser and the tensioner can still be ratcheted.
4. Turn the hex the way of the arrow on the hat: it clicks every 5°; the other way it must not turn.
   If the screw binds in the hat's hole (the self-tapping thread cuts into both parts), open the hat hole to 2 mm.
5. Wind each strand onto its groove (opposite directions), lead them to the joint, then tighten the loop with an
   8 mm spanner/socket. Pull the strand hard by hand: it must stay tight.

Report back: which hub fit and which pawl variant worked. Those numbers go into the script (`BORE_FITS`,
`PAWL_T`).

After fitting it, the joint moves 2× less per motor step than with the old 10 mm spool: re-calibrate that
joint's steps per radian (`K i s`).
