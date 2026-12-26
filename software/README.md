# Software

PC-side Python for Tendra Hand: the `tendra` package. The link to the real hand comes back with the new firmware; the old one, plus the arms, grasping and training code, is in [`archive/software/`](../archive/software/).

## The `Hand` API

```python
from tendra import SimHand

hand = SimHand()                  # MuJoCo simulation: 16 servos, 20 joints
hand.set_joint("index_pip", 0.8)  # radians, positive = closing
hand.wait()
print(hand.positions())
```

Each finger's DIP follows its PIP and has no servo.

| Module | What it is |
|---|---|
| `tendra/joints.py` | Joint names, order, limits, servo IDs and drum ratios (`V1`): the single Python source of truth |
| `tendra/hand.py` | `Hand` base class (the interface) |
| `tendra/sim_hand.py` | `SimHand`: the same API on MuJoCo; `step()`/`wait()` advance the physics; `set_positions()` puts the joints at a measured pose (digital-twin mirror) |
| `tendra/retarget.py` | **Retargeting**: 21 human hand landmarks → Tendra joint angles. Fingers by direct angle measurement, thumb by damped-least-squares optimisation on the MuJoCo model (with pinch handling), One Euro smoothing, open-hand calibration. |
| `tendra/lite_model.py` | `load_lite_model(path)`: the same model with simplified meshes (~15 % of the triangles, masses copied), much faster to draw. `SimHand(..., lite=True)` |
| `tendra/hand_view.py` | `HandView`: draws the hand into an image on demand (offscreen renderer), mirrored, with mouse rotate/zoom, or from a fixed model camera (`camera="view"`). For OpenCV windows |
| `tendra/hand_tracking.py` | Webcam + MediaPipe Hand Landmarker (pretrained network, model downloaded to `~/.cache/tendra/`), drawing helpers |
| `tendra/tendon.py` | Tendon calculator (`uv run python -m tendra.tendon`): strand force from servo torque, knotted-line safety factor and torque limit, sheath friction (capstan), stretch, joint stiffness, the antagonistic loop under load (`loop_response`: when a strand goes slack), minimum pretension, pretension per ratchet click. Line data are typical values until measured |
| `tendra/fingertip.py`, `tendra/tip_update.py` | Read fingertip v3 over serial, and update its firmware |

Tests: `uv run pytest` (from the repository root).
