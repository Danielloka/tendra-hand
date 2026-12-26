# Slim sensing tip on the owner's finger

> **Design only (2026-12-26).** Not printed. Its own circuit board is routed: [`../../electronics/fingertip_slim_flex/`](../../electronics/fingertip_slim_flex/README.md) (V3.2 does not fit). Wires to the palm: [`../finger_wiring/`](../finger_wiring/README.md).

The full sensing tip of [`../fingertip_v3/`](../fingertip_v3/FULL_TIP.md) fitted into the owner's own finger tip: 13 × 16 mm, 28.5 mm past the DIP axis, on the owner's joint.
See it in 3D: open [`viewer/index.html`](viewer/index.html) (needs internet).

| File | What |
|---|---|
| `ref/*.stl` | The owner's four parts (Fusion exports, world coordinates), unedited |
| `slim.py` | Builds and checks everything; all numbers at its top. Shared sizes come from `../fingertip_v3/full_params.py` |
| `make_pad.py` | Writes the place of every touch cell for the PC software |
| `magnets_only.py` | How well the magnets alone find the place of a touch |
| `out/film_template.svg`, `.dxf` | Shape to cut the pressure film, 1:1 |
| `out/*.stl`, `out/checks.json` | bone (with the owner's joint), shell_pad, shell_nail, cap, sleeve; check results |
| `viewer/make_viewer.py` | Builds the page's data and checks its force model against `wrench.py`. Run after `slim.py` |

## What differs from the owner's tip

- Width, length and joint are the same. The pad is fuller: about 1.2 mm in the middle at z 18-22, at most 1.4 at the edges (z 19.5), and 0.9 at
  the two corners by the joint.
- **Skin and touch grid curve sideways too** (owner, 2026-12-26): radius about 14 mm, the outer cells lean 18°. Skin over the grid
  0.52-0.76 mm, lying on the film everywhere. At the joint the sheet is flat across (it must be, for the fold); the curve grows from there.
- **One slit** in the sheet's middle from z 17.5 to the end makes two petals, because foil can't bend two ways at once. Worst strain
  2.0 % (squeezed, at a petal's rim), over 1 % on 4 of 195 mm². Flat on the table the petals stand 6.5° apart (`petal()`).
- **Cut the pressure film with [`out/film_template.svg`](out/film_template.svg)** (or `.dxf`), 1:1, 10.5 × 15.8 mm: two petals with a wedge
  between them. A straight slit is not enough: the petals would overlap by 0.9 mm and feel touches that aren't there.
- The sheet's edges lie tilted by 8.4° and are straight up to z 17.5, so the side strip can fold round the shell. The electronics on the
  back therefore sit 8.4° askew, under the cap.
- Two small cuts in the joint part, above the pins: under the board's fold (pad side), and a trench for the 4 wires (back, to +x).
- The shell floats 0.5 mm above the joint part.

## Checked (calculated)

- No part overlaps another; the shell can move 0.3 mm any way without touching the bone; shell walls ≥ 0.85 mm. The real board, folded, clears every hard part.
- Turned against `finger_2`: no contact from 0 to 85°, like the owner's tip. Both touch when bent backwards 5°, and at 95°.
- Force model: noise [138.0, 62.0, 51.0] mN (x / press / along, 8 readings). **Rated load 15 N + 9 N sideways:** the shell moves 0.31 mm, the hard
  stop is at 0.40. From about 19 N + 12 N it touches the stop, and force above that passes the sensor by.
- An independent review (2026-12-26) measured the STLs with its own scripts: no blocker. Its findings are fixed here: the skin floated up to
  0.16 mm above the film near the joint, a 0.35 mm wall, the film's shape, and checks that could not see them.
- **PC software:** `make_pad.py` writes the true place, direction and size of every cell to `software/tendra/pad_v35s.json`. Run it after `slim.py`.

- **Magnets alone** (one touch, perfect calibration): place within 2 mm at 1 N, 1 mm at 2 N, 0.4 mm at 5 N (95 % of readings); useless
  below 0.5 N. Several touches at once look like one in between. So: the grid finds the place, the magnets the force, and they check each other.

## Printing

- `shell_pad` standing on its open end, tip up (never pad face down: it is curved, supports would scar the touch face). `shell_nail` and `cap`
  nail side down. `bone` on its back, so that the 5 mm neck bends along the layers.

## Open points

- The cut for the board's fold just meets the top of the owner's tendon slot (x 0.5-2.5, z 5.23): a thin wedge stays there. Look at it on the first print.
- The skin has no squeeze at the cap's edge yet: decide it with the mould.
- Curved film may push on the cells a little by itself: zero every cell after assembly.

## Next

1. Skin mould, STEP files, print and dry fit with a paper board.
2. The thumb.
