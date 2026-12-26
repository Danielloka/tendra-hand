# Straight-tendon forearm (concept, version 3, 2026-12-23)

The box forearm (`../../forearm_outside`) without tubes: every strand runs **bare** from its spool to the wrist comb, so no
soft PTFE tube carries the tendon's push-back. **Designed and checked in CAD only: nothing is printed or measured.**

| | This concept | How found |
|---|---|---|
| Section, length | 73.9 x 78.8 mm; wrist centre to bottom 262 mm with the 18 mm fan base, 244 without | CAD |
| Turn per strand, comb included | mean 88 deg, max 131 deg | `join.py` |
| Pull left after the comb's bend | mean 91 % (worst 88 %) at mu 0.075; 84 % (78 %) at mu 0.15 | capstan formula, bearings 98 % assumed |
| Clashes, with servos, spools and wrist modules | 0 of 33,222 pairs | `check.py clash` |
| Service: spool off, bridge off, rods out, each servo out, screwdriver access, screws not touching | 0 problems in 142,640 tests | `check.py service` |
| Tension with the cover on | yes, 16 key holes | CAD |
| Printed parts | 16 designs, 33 pieces (16 are small tab blocks), plus the 16 spools | CAD |

**How it works.** Each face has 8 spools in 2 columns. The strand on the outside of its drum turns over a 683ZZ bearing, the
one on the inside over a plain 3 mm pin. Seen from the front each then runs straight to its own comb column; one polished
4 mm rod per layer turns it inward. A **bridge plate** holds the outer ends of the outer layer's dowels and both rods.

**Service.** Spool: cover off (4 screws), centre screw, pull. Outer-layer tendon: cover and bridge off (3 screws), lay it in.
Inner-layer tendon: it lies behind the outer layer's rod, so slacken the 8 outer tendons first, or feed it in through the comb.
Servo: cover off, slacken that face's 8 tendons, spools off, 12 wall screws, face off. Then 2 inner tab screws and 2 block
screws: the servo comes out with its tab block and cable. The other face stays closed.

**Changed after the review (version 1 is in `study/v1/`):** rods could not be inserted (now open slots); a dowel hole broke out of
its rib; the cover held dowels too loosely (now the bridge); strands would creep along the rods (now toothed combs); wrist
modules hit the walls (now rebates and bosses); servo swap; fan base. **Version 3** (second review; version 2 is in `study/v2/`): plastic behind the inner rod, shorter and thicker
teeth, colliding screws moved, a set-back rail with a loose tab block per servo, end clearances, rounded corners. Bearings MR63ZZ -> 683ZZ (about 110 N static, supplier listings).

**Open problems**
1. Friction and wear of bare braid on steel pins and rods are unknown. This decides the concept: measure first.
2. The teeth between neighbouring strands are only 0.45 mm thick where two strands share a column. Test print.
3. The conduit across the wrist and palm is not solved here, and the comb needs a hard rounded lip.
4. The most loaded bearing carries 107 N at the 75 % cap (rating about 110 N) and 144 N at stall: no margin. Never lift the cap.
   Hand calculation at stall: plastic up to 23 MPa, rods 300 MPa (`strength.py`).
5. The face walls need print supports (rib on one side, lugs on the other). No DFM run yet. Airflow is not calculated.
6. Version 3 has not been reviewed independently.
7. The fan sucks from below: leave at least 8 mm free under the base.
8. The cable grommet was modelled as a 6 x 6 x 4 mm block: measure a real servo.

**Buy (per forearm):** 16 x 683ZZ; hardened dowels 3 x 12 (16), OD 5 collars (16) and 3 x 20 (16); 4 polished hardened rods 4 x 30; brass tube 4 x 3;
fan 40 x 40 x 10, 5 V; M3 fan screws; M2 x 8 screws, M2 x 6 for the servo tabs and tab blocks.

**Run** (`uv run --no-project --python 3.12 --with cadquery --with numpy --with scipy python <file>`; `fast.py` also needs numba):
`columns.py` (joint to spool) -> `ZX=9 LAT=0.045 fast.py P|N SEED SECONDS` (pins) -> `join.py` -> `cad.py <parts>` -> `check.py clash|service` -> `asm.py`.

**Fusion:** project "Tendra Forearm V3", design "Tendra Forearm V3 - straight tendons". `fusion_data.py` writes the placements it was built from.
The code here is the source: a change in Fusion does not come back by itself.
