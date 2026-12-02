---
name: regen-models
description: Regenerate the MuJoCo models (v0, v1 right/left, wrist) and the mirrored left-hand export in the right order, then run the tests. Use after changing a converter (sim/convert*.py), hardware/robot_description/v1_export/, the tendon router, dip_linkage or mirror_export, or when pytest says a model is stale.
---

# Regenerate the robot models

The generated models in `sim/models/` and `hardware/robot_description/v1_export_left/` are committed, and `uv run pytest` fails if any is stale. Each step reads the output of the one before, so **the order matters**. Details: `sim/CLAUDE.md`.

1. **V1 tendon routes** (only if `hardware/cad/tendon_router.py` or `dip_linkage.py` changed): `uv run python hardware/cad/tendon_router.py` (writes `tendon_routes.json`; it reads the DIP pin positions from `dip_linkage.py`, whose own `main()` only prints them), then `uv run pytest hardware/cad/tests -q`.
2. **Left-hand export:** `uv run python hardware/cad/mirror_export.py` (writes `v1_export_left/` from `v1_export/`).
3. **V1 hands:** `uv run python sim/convert_v1.py` (both sides by default).
4. **V1 wrist:** `uv run python sim/convert_v1_wrist.py` (reads the step-3 output; both sides).
5. **V0 hand** (only if `sim/convert.py` or the raw `fusion_export/` changed): `uv run python sim/convert.py`.
6. **Tests:** `uv run pytest -q` (takes ~3 min on the laptop; run it in the background).
7. Check `git status`/`git diff --stat`: only the expected models should have changed. If a model changed when you didn't expect it, find out why before committing.
8. If the GPU env could be affected (scene, hand or env change), remind the owner that the Colab kit must be rebuilt: `uv run python sim/colab/make_train_notebook.py --run <name>`.

Report which steps ran, what changed and the test result.
