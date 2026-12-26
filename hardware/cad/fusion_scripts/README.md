# Fusion scripts

Python scripts that run inside Fusion (Autodesk Fusion API). Each script lives in its own folder with a `.py` and a `.manifest` of the same name.

**Run one:** Fusion → **Utilities → Scripts and Add-Ins** → **+** (add from device) → pick the script's folder → select it → **Run**.

Run design-changing scripts on a **copy** of the design, or check the version history afterwards.

| Script | What it does | Changes the design? |
|---|---|---|
| `TendraInspect` | Writes `inspect_output.txt` with components, bodies, joints and axis positions (world mm) | No |
| `ExportFullHand` | Exports the real hand ("Tendra Hand - full hand") to `robot_description/full_hand_raw/` for `hardware/cad/full_hand.py`. Changes nothing in Fusion; stops if a joint axis no longer matches a hole | No |

Output files (`*_output.txt`) are not committed.
