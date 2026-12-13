# Print files

Printable parts (STL/3MF), grouped by finger/assembly.

Current materials:
- Rigid skeleton: **PLA or PETG**
- Fingertip pads (planned): **TPU**

Document print settings (layer height, infill, walls, orientation, supports) next to the files.

## `v0/`: V0 prototype parts

| File | What | Print |
|---|---|---|
| `spool_r5.stl` | Tendon spool for the 28BYJ-48, 5 mm radius: **2× the pull** of the original 10 mm spool, half the speed. Two grooves (flex / ext strand), a tie hole through the outer flange next to each, double-D bore for the 5 mm shaft (slide fit, add a drop of glue if loose). Made by `hardware/cad/spool_v0.py` (`--radius` for other sizes). | PLA/PETG, flat side down, 0.12–0.16 mm layers, 100% infill (it's tiny), no supports |

After fitting a 5 mm spool, the joint moves about **twice as far per motor step**, so re-calibrate that joint's steps per radian (`K i s`, roughly double the old value). Thread each strand from its groove through its tie hole and knot it on the outside; wind flex and ext in opposite directions.

## `v0/ratchet_spool/`: small ratchet tensioner spool for the 28BYJ-48

The forearm ratchet spool scaled down for the test motor's 5 mm double-D shaft: spool radius 5 mm, Ø 16 mm, 8 mm
hex, 0.44 mm per click, one M2 screw through the tensioner's hat into the hub. Two bore fits and three pawl variants on one plate. Made by
`hardware/cad/spool_ratchet_v0.py`; settings and test steps in [`v0/ratchet_spool/README.md`](v0/ratchet_spool/README.md).

## `forearm/spool_test/`: forearm ratchet spool test set

Hubs, three tensioner pawl variants and a test stand (no servo needed). It tests the fit and the ratchet before the
16 PETG sets are printed. v2 (2026-12-10): spool radius 5 mm, hat on the tensioner + one screw, deeper anchor tunnels. v3 (2026-12-11): taller hat = journal of the tip bearing, + a bearing boss test piece. Made by `hardware/cad/forearm/print_spools.py`; print settings and the test steps are in
[`forearm/spool_test/README.md`](forearm/spool_test/README.md).
