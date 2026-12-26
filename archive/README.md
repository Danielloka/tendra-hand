# Archive (inactive)

Everything from before the real hand, **Fusion "Tendra Hand - full hand"** (owner, 2026-12-26). Kept to look things up or bring a part back. **Not used, not tested, not kept up to date.** Paths mirror the repo root: `archive/sim/twin.py` was `sim/twin.py`.

| Folder | What |
|---|---|
| `firmware/` | V0 stepper firmware, `hand_v1` servo firmware (0.5.0), `finger_test`, `tactile_bench`, the SCS0009 version, their host tests; old `README.md` and `NOTES.md` |
| `sim/` | V0 model and converter, wrist model, digital twin, grasp training and evaluation, Colab kit, dataset export |
| `software/` | serial link (`real_hand`, `fake_esp32`), V0 calibration, arms, grasp scene, synergies, postures, RL, GPU training, wrist tracking, fingertip v1 reader; `trimmed/` = full versions of files that stayed active but were shortened |
| `hardware/` | V0 (STEP, raw URDF export, print files, spools), old V1 palm file, tendon router and Fusion scripts, forearm concepts and the "outside" forearm |
| `website/` | older 3D models for the site and their scripts, the prototype's assembly page |
| `.claude-agents/` | agent that tested the serial link |

**Bring something back:** the git tag `before-archive-2026-12-26` is the last commit where all of it worked together. Move one part with `git mv archive/<path> <path>`, or look at the whole old project with `git worktree add ../tendra-old before-archive-2026-12-26`.

**Old hand numbers:** the archived grasping, postures and policies were made for the old thumb. The `hand_v1` firmware has the new limits and drum ratios but was never flashed with them: recalibrate and run `C i limits` first.

Licences are the same as in the original folders: `hardware/` CERN-OHL-S-2.0, code Apache-2.0.
