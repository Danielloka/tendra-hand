# CAD

Source design files for the hand.

- `*.f3d`: Fusion 360 archives (the source of truth)
- `*.step`: neutral exports so people without Fusion can open and modify the design
- `fusion_scripts/`: Fusion API scripts (see its README).
- `full_hand.py`: the real hand, from Fusion "Tendra Hand - full hand" to `../robot_description/v1_export/` (light meshes, joints, drums, spool places).
- `dip_linkage.py`: the DIP-PIP coupling bar of each V1 finger (pin positions found per finger from the middle-phalanx length in `hand_v1.json`, so DIP ≈ 0.75 × PIP). `full_hand.py` writes the result into `tendon_routes.json` (`coupling.linkages`); `uv run python hardware/cad/dip_linkage.py` prints it.
- `palm/` (**older design**, kept because the wrist, forearm and wiring scripts read its sizes): the palm for the V1 fingers (CadQuery, 2026-12-03): sheaths from the wrist stop right under each finger, frame + dorsal cover, thenar tower for the V2 thumb. All sizes in `palm/params.py`; see `palm/README.md`.
- `palm_cover/`: cover for the back of the real palm (CadQuery, 2026-12-26; not in Fusion or printed yet); see `palm_cover/README.md`.
- `wire_tray/`: how four thin wires cross a finger joint, and a small bending rig that tests it (CadQuery, 2026-12-24); see `wire_tray/README.md`.
- `fingertip/` (**older design**, kept because fingertip v3 uses its shape code): the sensing fingertip (CadQuery, 2026-12-05): a replacement distal phalanx with 5 magnetic taxels under a two-layer silicone skin, a screwed-on nail, and the casting moulds. All sizes in `fingertip/params.py`; see `fingertip/README.md`.
- `mirror_export.py`: reflects `v1_export/` into `../robot_description/v1_export_left/` (the left hand for the two-arm sim; mirror plane x = -27.53 mm). `--check` reports if it is stale. Re-run after every export.


## Tendra Hand V1

Fusion design **"Tendra Hand - full hand"** (since 2026-12-26). Workflow after a change:
1. In Fusion, run the script `ExportFullHand` (reads only)
2. `uv run --with manifold3d python hardware/cad/full_hand.py`
3. `uv run python hardware/cad/mirror_export.py && uv run python sim/convert_v1.py`, then `uv run pytest`

