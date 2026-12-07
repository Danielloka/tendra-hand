# Thumb base seat (2026-12-06)

Where the V2 thumb's rotation axis should meet the new palm. The thumb mechanism is unchanged;
only its place and aim on the palm are varied.

```
uv run python -u research/experiments/2026-12-06-thumb-base-seat/search.py
uv run python -u research/experiments/2026-12-06-thumb-base-seat/focus.py
```

`seats.png` shows the current seat, the Fusion 45° seat, and the same 45° axis moved back into the palm.
The palm built from that seat is `hardware/cad/palm/out_seat/palm_chassis.step` (the palm in `params.py`
is unchanged). Numbers are in `research/log.md`.
