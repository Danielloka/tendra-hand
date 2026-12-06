# CAD

Source design files for the hand.

- `*.f3d`: Fusion 360 archives (the source of truth)
- `*.step`: neutral exports so people without Fusion can open and modify the design
- `fusion_scripts/`: Fusion API scripts (see its README). `TendraHandV1/` builds the full v1 hand.
- `tendon_router.py`: v1 tendon routes + forearm servo layout (single source of truth for the CAD channels and the MuJoCo tendons). Run `uv run python hardware/cad/tendon_router.py`; tests in `tests/` (run by `uv run pytest`).
- `dip_linkage.py`: the DIP-PIP coupling bar of each V1 finger (pin positions found per finger from the middle-phalanx length in `hand_v1.json`, so DIP ≈ 0.75 × PIP). `tendon_router.py` writes the result into `tendon_routes.json` (`coupling.linkages`); `uv run python hardware/cad/dip_linkage.py` prints it.
- `palm/`: the new palm for the V1 fingers (CadQuery, 2026-12-03): sheaths from the wrist stop right under each finger, frame + dorsal cover, thenar tower for the V2 thumb. All sizes in `palm/params.py`; see `palm/README.md`.
- `fingertip/`: the sensing fingertip (CadQuery, 2026-12-05): a replacement distal phalanx with 5 magnetic taxels under a two-layer silicone skin, a screwed-on nail, and the casting moulds. All sizes in `fingertip/params.py`; see `fingertip/README.md`.
- `palm.f3d`: the V1 palm on its own (owner, 2026-12-03), the starting point for `palm/` (finger seats measured from it).
- `mirror_export.py`: reflects `v1_export/` into `../robot_description/v1_export_left/` (the left hand for the two-arm sim; mirror plane x = -33.5 mm). `--check` reports if it is stale. Re-run after every `tendon_router.py` or Fusion export change.

When the design changes, export both, and re-export the URDF into `../robot_description/fusion_export/`.

## Tendra Hand V1

Fusion design **"Tendra Hand V1"** (a copy of "Hand assebly"). Workflow after a change:
1. `uv run python hardware/cad/tendon_router.py` (if routes/layout changed) and `uv run pytest hardware/cad/tests`
2. In Fusion, run the `TendraHandV1` stages (each skips itself if already applied), then stage `export`
3. `uv run python sim/convert_v1.py && uv run pytest`

- `spool_v0.py`: parametric tendon spool for the V0 hand's 28BYJ-48 steppers (OpenCASCADE, writes `hardware/print/v0/spool_r<radius>.stl`). Run: `uv run --with cadquery-ocp python hardware/cad/spool_v0.py [--radius 5]`.
