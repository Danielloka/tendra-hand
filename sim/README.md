# Simulation

The **MuJoCo** model of the real hand (Fusion "Tendra Hand - full hand") and tools to look at it and move it. The older models, digital twin, arms and grasp training are in [`archive/sim/`](../archive/sim/).

## Quick start

From the repository root (needs [uv](https://docs.astral.sh/uv/)):

```bash
uv sync                          # create the Python 3.12 environment (first time only)
uv run python sim/view.py        # open the hand in the MuJoCo viewer
uv run python sim/view.py --left # the mirrored left hand
uv run python sim/teleop.py      # webcam: your hand moves the simulated hand
```

Move the joints with the sliders under **Control** in the right-hand panel.

## Files

| File | What it does |
|---|---|
| `convert_v1.py` | Turns the export (`hardware/robot_description/v1_export/` and `v1_export_left/`) into the two models: bodies, joints, masses, tendons, 16 servo actuators |
| `models/tendra_hand_v1.xml`, `tendra_hand_v1_left.xml` | The generated models (**don't edit by hand**) |
| `view.py` | Interactive viewer |
| `teleop.py` | Webcam teleoperation: MediaPipe hand tracking → `tendra.retarget` → the simulated hand |
| `tests/` | Model checks: `uv run pytest` |

After a change in the hand:
```bash
uv run python hardware/cad/mirror_export.py && uv run python sim/convert_v1.py && uv run pytest
```

## v1 model (full hand, tendon-driven)

- **20 joints, 16 actuators** in **servo-ID order** (same as `software/tendra/joints.py`): `index_pip, index_mcp_flex, index_mcp_abd, thumb_ip, thumb_mcp_flex, thumb_cmc_flex, thumb_cmc_rot`, then middle, ring, little (`pip, mcp_flex, mcp_abd` each). Actuator names = joint names. The four finger DIPs have no actuator: each follows its PIP (DIP ≈ 0.75 × PIP) through a joint equality `<f>_dip_coupling` that uses the coupling linkage's exact curve (`hardware/cad/dip_linkage.py`).
- **Sign convention** (positive = closing), written by the export and checked against the geometry: finger flexion bends toward the palm (-Y); finger `mcp_abd` moves toward the thumb (+X); `thumb_cmc_rot` swings the thumb across the palm (-X); thumb flexion (`cmc_flex`, `mcp_flex`, `ip`) curls it across the palm (-X).
- **Tendons.** Every servo joint has one loop of two strands, `<joint>_flex` and `<joint>_ext` (32 strands). The loop wraps a drum on the joint's child segment (7 mm for `thumb_cmc_rot`, 6 mm otherwise) and is tied to it, so the joint changes the strand length by exactly the drum radius per radian: the flex strand shortens and the ext strand lengthens by the same amount, and the loop stays tight. Strands of more distal joints cross every joint they pass **exactly on its axis**, so those joints don't change their length (no coupling). In the palm and forearm the strands follow `tendon_routes.json` down to the spool tangent points. Each finger's DIP-PIP coupling bar is a grey passive tendon `<f>_dip_link` between its two pins (on the proximal and distal phalanges); its length stays constant along the coupling curve (tested), which checks the linkage geometry.
- **Actuation.** One actuator per servo pulls its joint's flex strand. `ctrl` is the **joint angle in radians** (0 = joint straight); the servo turns `servo_per_joint` = drum / 5 mm spool times that (1.2–1.4). The gains are SCS0009-like: kp 2 N·m/rad, torque limit 0.095 N·m at the servo (half of stall, ≈19 N of tendon force), both scaled to the joint by the ratio. MuJoCo tendons can push as well as pull, so one actuator on the flex strand stands in for the whole loop. Pretension, friction and line stretch are not modelled.
- Keyframes `open` and `fist`.
- **Known limits:** collisions use convex hulls. Palm ↔ thumb_metacarpal is excluded because the palm's hull fills the pocket for the thumb base. Toward a straight neighbour, a finger can adduct only about 4–5° before touching it (8 mm gap). That is real geometry.

NVIDIA Isaac Sim/Lab may be added later on a machine with an NVIDIA GPU.
