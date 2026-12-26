# 3D models

`hand.glb` is the 3D hand the whole site shows: the real design, rigged so every joint bends. It is made by a script from the
exported Fusion design (`hardware/robot_description/v1_export/`), so never edit it by hand. Re-run it (about a minute) after the export changes:

```
uv run --with trimesh --with manifold3d python website/scripts/hand-to-glb.py
```

Then open `/dev/hand` (the hand lab) and check every preset. Keep the file under 3 MB: it loads on the homepage.

## Coordinate frame

| | |
|---|---|
| Up (+Y) | toward the fingertips |
| Toward the camera (+Z) | the **palm** side |
| +X | the **thumb** side (it's a right hand seen from the palm) |
| Units | metres (the site rescales so the node `hand` has a fixed height) |

## Node names (this is what makes the hand move)

```
arm
├─ forearm · wrist_link · motor_01 … motor_16 (servo + spool)
└─ hand
   ├─ palm · palm_cover · tubes_hand
   └─ index_mcp_abd → index_mcp_flex → index_pip → index_dip → index_tip   (same for middle, ring, little)
      thumb_cmc_rot → thumb_cmc_flex → thumb_mcp → thumb_ip → thumb_tip
```

- A joint node's **origin** is the pivot and its **local X axis** is the rotation axis; a **positive** turn closes the hand.
- `arm.extras.strands`: the real start and end of all 32 tendons, for the glowing cords. `palm_cover`, `tubes_*` and `lead_*` are the back cover, tubes and motor cables (`scripts/hand_details.py`).
- `extras.explode` on a node is how far it moves (metres, in its parent's frame) in the exploded view.
- How far a slider value of `1.0` turns a joint: `JOINT_RANGE` in `src/components/three/rig.ts`.

If `hand.glb` can't load, the site shows a simple procedural hand (`placeholderHand.ts`).

The older models (first prototype, unrigged five-finger hand) and their scripts are in `archive/website/`.
