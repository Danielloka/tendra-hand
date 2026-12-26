# Robot description

Kinematic/physical models of the hand.

- `v1_export/`: the v1 hand (20 joints, 16 servos), the real hand (Fusion "Tendra Hand - full hand"), written by the Fusion script `ExportFullHand` and `hardware/cad/full_hand.py`: `hand_v1.json` (parts + joints, world mm, all joints at 0; axes closing-positive), `meshes/*.stl`, and `tendon_routes.json` (measured drums and spool places, schematic strand paths). `sim/convert_v1.py` turns it into `sim/models/tendra_hand_v1.xml`.
- `v1_export_left/`: the **mirrored left hand**, generated (don't edit) from `v1_export/` by `hardware/cad/mirror_export.py` (reflection across x = -27.53 mm, the hand's mirror plane; STL winding reversed). `uv run python hardware/cad/mirror_export.py` rebuilds it, `--check` fails if it is stale; `uv run pytest` checks that too. Re-run after every new `v1_export/`.

The MuJoCo models are generated from these by `sim/convert_v1.py`. V0's raw URDF export is in `archive/`.
