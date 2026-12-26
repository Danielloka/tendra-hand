# Palm back cover

Closes the open back of the palm of the real hand (Fusion "Tendra Hand - full hand") and hides the tendon tubes. One printed part, about 16 g, 2 mm thick, with the name engraved.

```
uv run --with cadquery --with trimesh --with manifold3d --with networkx --with scipy python hardware/cad/palm_cover/palm_cover.py
```

- `out/palm_cover.step` is in the hand's own coordinates: insert it in the full-hand design at the origin and it lands in place.
- The script checks it against the palm, wrist link, thumb base and all fingers swung 20 degrees to each side: no overlap.
- **Not in Fusion and not printed yet.** It is located by two tongues but has **no screws**: the palm has no holes for them. Decide on screws, clips or magnets before printing.
- The thumb's housing stays uncovered, because the thumb turns there.
