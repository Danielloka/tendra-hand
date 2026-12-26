# 3D viewer of the full sensing tip

Open `index.html` in a browser (needs internet for three.js).

- **Parts:** turn it, pull it apart, cut it open, hide parts, tap a part to read what it does.
- **How it works:** press the fingertip and pull sideways, in four steps: touch grid, floating shell, slipping, what the robot gets. The map, the magnet sensors and the result change while you press. `index.html#touch`, `#force`, `#slip` and `#answer` open a step directly.

| File | What |
|---|---|
| `make_viewer.py` | Builds `data.js` from `out_full/*.stl`, `full_params.py`, `wrench.py` and the board's `layout.json` (about 20 s). Run it again after a CAD or board change; the command is at its top |
| `model.js` | The force model of `../wrench.py`, small enough to run while you press |
| `test_model.py` | Checks `model.js` against `wrench.py` (needs node). Run it after `make_viewer.py` |

**Real:** the printed parts and skin (STLs), the board layout (folded by calculation), and the shell's movement and magnetic field (our simulation, not measured).
**Simplified:** chips, connector and silicone pads are boxes of the right size and place. The shell's movement is drawn 3 × larger. How the pressure spreads over the grid, the skin's grip (0.8) and the vibration line are estimates. The cable, glue and thread are not shown.
