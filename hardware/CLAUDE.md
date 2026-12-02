# hardware/CLAUDE.md — Mechanical design details

> Loaded when Claude works in `hardware/`. Project-wide rules, the sign convention and V1's joint/servo list are in the root `CLAUDE.md`; pins and power in `firmware/CLAUDE.md`.

## V0 prototype (thumb + index)

- 3D-printed rigid skeleton, PLA/PETG. TPU fingertip pads are planned.
- **Tendon-driven.** Each joint is driven independently by **one motor that both flexes and extends** it (an antagonistic tendon loop on one spool).
- **Tendon routing:** each joint's own loop wraps a drum on the child segment (PIP drum groove radius ≈ 6 mm, from the STEP) and is tied through a hole in it. Loops for more distal joints pass through slots near the joint axes; open slots cause coupling, so pass-through tendons should cross each joint **exactly on its axis** (owner's choice, 2026-09-27). Done for the whole index in Fusion (PIP by `TendraPipPinch`, MCP flex + sideways by `TendraIndexPinch`, sideways slit edges filleted 0.4 mm; not yet printed); the thumb is still open. Tendon: 0.4 mm fishing line.
- Motor spool: **radius 1 cm** (diameter 2 cm) on the printed prototype; a 5 mm spool (2× pull, `hardware/print/v0/spool_r5.stl`, from `hardware/cad/spool_v0.py`) was made on 2026-09-29 for the index knuckle, which extends hard and grips weakly, so one output revolution pulls ≈62.8 mm of tendon, or ≈0.031 mm per full step. The joint-side moment arm is unknown, so steps-per-radian is **calibrated empirically** per joint.
- **Actuators now:** 8× **28BYJ-48 (5 V)** unipolar steppers + **ULN2003** driver boards.
  - Gear ratio ≈ 63.68:1, so **≈2038 steps/output rev (full-step)** and ≈4076 (half-step). Top speed ≈ 15 rpm.
  - Open loop, with no position feedback. **Homing is manual:** before power-up the owner straightens every joint, and that pose is `q = 0`.
- **Controller:** **ESP32-S3-N16R8** (16 MB quad flash, **8 MB octal PSRAM**), connected to the PC over **USB-C (native USB CDC)**.
- **Planned upgrade:** **Feetech SCS0009** smart servos (half-duplex TTL bus, daisy-chained, addressable IDs, 5 V, position feedback), via the **FE-URT-1** signal converter (owner has it). This fixes homing, feedback and the pin-count problem.

## Tendra Hand V1 (designed 2026-09-28, not built yet)

- **20 joints / 16 SCS0009 (since 2026-10-01):** 4 fingers × (`mcp_abd`, `mcp_flex`, `pip`, `dip`) + a **4-DOF thumb** (`cmc_rot`, `cmc_flex`, `mcp_flex`, `ip`; the owner had the 5th thumb joint `thumb_mcp_abd` removed on 2026-09-29). **Each finger's DIP is coupled to its PIP** (DIP ≈ 0.75 × PIP, owner's decision 2026-10-01; mechanism: a rigid bar, chosen 2026-10-02), so it has no servo; the thumb IP stays independent. v0's `thumb_mcp` is `thumb_mcp_flex` in v1. Servo ID = protocol order = MuJoCo actuator order: 1–3 index (pip, mcp_flex, mcp_abd), 4–7 thumb (ip, mcp_flex, cmc_flex, cmc_rot), 8–10 middle, 11–13 ring, 14–16 little (each pip, mcp_flex, mcp_abd). Firmware 0.4.0 (`RealHand` refuses the old 20-servo 0.3.x). Source: `firmware/include/config_v1.h`; Python: `tendra.joints.V1` (`couplings`, `all_joint_names`, `expand()`).
- **Fusion design "Tendra Hand V1"** (cloud copy of "Hand assebly", which stays untouched), built by `hardware/cad/fusion_scripts/TendraHandV1/` in stages. The fingers are index copies with human length ratios; the thumb keeps the prototype's one-piece proximal phalanx (stage `thumb_unhinge` removed the 5th-DOF hinge built earlier).
- **Tendon routing:** every servo joint = one antagonistic loop (flex + ext strand) on a drum on the child segment and a **5 mm spool** on its servo (same spool on all servos). Drums: finger `mcp_flex` **7 mm** (14 mm groove, the most that fits), `thumb_cmc_rot` 7.5 mm, all others 6 mm, so `servo_per_joint` = drum / spool = 1.4 / 1.5 / 1.2. **DIP coupling (linkage, 2026-10-02):** one rigid bar per finger crosses the middle phalanx diagonally: pin A on the proximal phalanx ≈ 3.5 mm from the PIP axis (back side), pin B on the distal phalanx ≈ 4.5 mm from the DIP axis (palm side); bar 17.7–24.9 mm per finger. Pin positions per finger from `hardware/cad/dip_linkage.py` (searched within the phalanx, axis clearance ≥ 2 mm, no toggle), written into `tendon_routes.json` (`coupling.linkages`); DIP stays within 0.6° of 0.75 × PIP over −5…95°. Chosen over a coupling tendon: no tensioning, no creep or slack (the DIP has no servo to take it up). **Modelled in Fusion (2026-10-03, stage `linkage`):** per finger two plates (on the proximal and distal phalanx, −x side, with pegs) and the bar outside them; interference check against the finger parts: none. Not yet exported or printed. Each of the 32 servo strands has its own channel: 1.2 mm bore for 6 mm at the entry, then 2.2 mm for a 1 × 2 mm PTFE tube, S-curves with bend radius ≥ 15 mm, through the palm and a 12 mm wrist plate, then a straight line down to its spool. Single source of truth: `hardware/cad/tendon_router.py` → `hardware/robot_description/v1_export/tendon_routes.json` (tested in `hardware/cad/tests/`); the CAD channels and the MuJoCo tendons both read it.
- **Forearm** (under the palm, z −153…−30): servo shafts point inward, two levels × front/back (the third level is now empty); deeper levels sit closer to the centre so no strand is blocked. Fingers: `mcp_flex` front level 1, `pip` front level 2, `mcp_abd` back level 2 (the DIP servos' old slot, for a gentler S-curve; min bend 17 mm). Room for the ESP32-S3 + FE-URT-1 on level 3.
- **Known limits:** fingers adduct only ~4–5° toward a straight neighbour; index strands bend up to 56° entering the palm (they must pass beside the thumb bay); the thumb's routing is being reworked (2026-09-29, concept A: base plate 4 mm lower, hollow journal with PTFE sheaths up the rot axis to a boss on the metacarpal, cmc_rot drum r 7.5 so **`thumb_cmc_rot` servo_per_joint = 1.5** (5 mm spool), thumb servos re-slotted; router + tests done; base and the metacarpal's cmc_flex drum built in Fusion; palm/forearm need a rebuild for the 16-servo layout; how the sheaths enter the metacarpal is still open (its front half is too thin); see `research/experiments/2026-09-29-thumb-routing/`).
- **Sensing:** none yet. A camera for vision-based grasping comes later.

## Raw Fusion export (`robot_description/fusion_export/`)

- Raw export location: `hardware/robot_description/fusion_export/` (moved from the root `Hand_description/` on 2026-09-26, with the owner's approval).
- Source of truth: the owner's **Fusion 360** design. It is exported with the **fusion2urdf** plugin (a ROS 1 package: xacro, `package://` paths, Gazebo files).
- The raw export is kept **unedited** so it can be re-exported at any time (a PreToolUse hook blocks edits there). A **conversion script** produces the clean models (renamed joints, flexion-positive axes, fixed mass/inertia, MuJoCo MJCF with tendons/actuators). Put fixes in the script, not in the raw export.
- Known export problems (found 2026-09-26):
  - Material is **steel** (7850 kg/m³, total 821 g); it should be PLA/PETG.
  - Inertias are rounded to 1e-6 and two are invalid (`Indexfix_1`, `Indextip_1`). Recompute them from meshes.
  - Placeholder effort/velocity limits of 100.
  - Joints 7 and 8 have opposite axis signs.
  - `Indexfix_1.stl` has 2 open edges.
  - The export's `LICENSE` and `package.xml` are fusion2urdf template leftovers, not the owner's.
- Joint limits in the URDF are **close to the real hand's** (owner-confirmed).
- After changing `v1_export/`, `tendon_router.py` or `mirror_export.py`, regenerate: `uv run python hardware/cad/mirror_export.py` → `uv run python sim/convert_v1.py` → `uv run python sim/convert_v1_wrist.py`, then `uv run pytest`. Model details: `sim/CLAUDE.md`.
