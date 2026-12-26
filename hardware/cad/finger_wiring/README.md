# Sensor wires down the finger

> **Design only (2026-12-24).** Nothing is printed. Print one PIP pair first.

Four thin wires (36 AWG) run from the slim sensing tip down the finger's thumb side (+x) to the hub in the palm. See them in
[`../fingertip_slim/viewer/index.html`](../fingertip_slim/viewer/index.html): *Wire path* and *Into the palm*.
Why it is built this way: [`../../electronics/hand_wiring/`](../../electronics/hand_wiring/README.md).

```bash
uv run --no-project --with numpy --with scipy --with trimesh --with manifold3d --with shapely --with networkx --with rtree python hardware/cad/finger_wiring/wiring.py
```

| File | What |
|---|---|
| `wiring.py` | All sizes at the top; builds the parts, finds the way through the palm, runs the checks |
| `tray.py` | The wires' shape in a joint at every angle (elastic wire between two clamps) |
| `out/top_*.stl`, `out/base_*.stl` | The covers. `top` = roof, channel and the lid of the joint above; `base` = 0.3 mm floor and the ring of the joint below |
| `out/finger_*.stl` | The owner's parts with pilot holes for the screws (Ø1.3, 3 deep). `ref/` stays unedited |
| `out/clip_palm.stl` | Glued to the back of each knuckle post, 4 per hand |
| `out/checks.json`, `out/route.json` | Results; the wires' path |

## Build

1. Print `base_*` floor down and `top_*` outside down. `top_finger_end` has an arm that a hard snag could split along the layers: use
   PETG and support the arm. Try a gap test first: the lid runs 0.2 mm over the ring.
2. Solder the wires at the tip. Lay them in each `top`, close with the `base`, and screw both on: M1.6 × 4 self-tapping, pan head
   up to Ø3.2 × 1.3, **7 per finger**. The tip's own screw has only 0.45 mm of wall: add a drop of glue.
3. **The tendon pins** (owner: 2 mm aluminium rods the tendons slide over; 4 per finger, at y ±2, z −36.52 and −70.52): cut them
   **12.6 mm** long, round the ends, and push them in from the side without wires (−x). The cover's floor stops them on the wire side;
   a tiny drop of glue on the open side stops them there. They can be changed without opening the wires.
4. Order: from the palm to the tip. Taking apart goes from the tip to the palm.
5. Leave **14.5 mm** of wire in each round tray and **13.7 mm** behind the sideways joint. One drop of silicone at both ends of the bracket.
6. Cut lengths: index 205, middle 200, ring 200, little 205 mm, 45 mm of it spare at the ends.

## Checked (calculated)

- Covers, screw heads, tip and bones: no contact from −5 to 85/95/90° (DIP / PIP / MCP), nor against the palm at ±15° sideways.
- The tendon pins: clear of the covers, screws and wires at every angle, and free to go in from the open side.
  In the owner's own parts the next bone touches a pin from about 90° at the PIP and MCP: that is where those joints stop.
- Smallest bend: 2.7 mm in the trays (moving), 1.5 mm in the bracket (not moving).
- The way into the palm goes through the gap between the knuckles and the back cover, at least 0.9 mm from every tendon tube.
  The palm and its cover stay as they are.
- Reviewed by an independent agent; its findings are built in (ribs that hold the wires, rounded mouths, bigger gap, split parts).

## Not proven

- **Wire life.** The [bending rig](../wire_tray/) must pass 100,000 cycles first.
- Print accuracy at the 0.2 mm gap.
- Covers add 2 mm on one side, so neighbouring straight fingers touch a little earlier when squeezed together (by about 0.75°, measured at 1.9 mm).

## Open

- The hub board needs four notches, 3 wide × 3 deep, in its upper edge at x −28, −34, −40, −46 (palm frame): the cover sits right on
  that edge. The board is not drawn yet.
- The thumb.
