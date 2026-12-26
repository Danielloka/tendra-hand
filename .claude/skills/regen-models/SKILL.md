---
name: regen-models
description: Regenerate the MuJoCo models (right and left hand) and the mirrored left-hand export in the right order, then run the tests. Use after changing a converter (sim/convert_v1.py), hardware/robot_description/v1_export/, full_hand.py, dip_linkage or mirror_export, or when pytest says a model is stale.
---

# Regenerate the robot models

The generated models in `sim/models/` and `hardware/robot_description/v1_export_left/` are committed, and `uv run pytest` fails if any is stale. Each step reads the output of the one before, so **the order matters**. Details: `sim/CLAUDE.md`.

1. **V1 export** (only if the Fusion design "Tendra Hand - full hand", `hardware/cad/full_hand.py` or `dip_linkage.py` changed): run the Fusion script `ExportFullHand` (needs the design open; skip it if only the Python changed), then `uv run --with manifold3d python hardware/cad/full_hand.py` (about 1 min; add `--routes` to write only `tendon_routes.json`).
2. **Left-hand export:** `uv run python hardware/cad/mirror_export.py` (writes `v1_export_left/` from `v1_export/`).
3. **Models:** `uv run python sim/convert_v1.py` (both sides by default).
4. **Tests:** `uv run pytest -q` (takes ~3 min on the laptop; run it in the background).
5. Check `git status`/`git diff --stat`: only the expected models should have changed. If a model changed when you didn't expect it, find out why before committing.

Report which steps ran, what changed and the test result.
