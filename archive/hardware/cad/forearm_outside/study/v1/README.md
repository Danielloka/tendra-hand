# Spools-outside forearm (concept study, 2026-12-19)

The owner's idea (drawing 2026-12-19, "like 1X NEO"): the tendon tubes run **on the outside** of the forearm, each
ends in a **stop** right above its own spool, the **spool sits outside** the body so a tendon is easy to thread, knot
and tension, and a **screwed-on cover with a bearing** stiffens it. One identical module per motor. Not a decision:
the current bay (`../forearm/`) is unchanged.

## Concept

- **4 identical levels**, each 4 × HLS3606M in a pinwheel round a 20 × 20 cable channel; every shaft points out
  through one face. Body 75.2 mm square, **114.2 mm square over the covers**.
- **One module per servo (all 16 the same):** spool (same ratchet hub + tensioner as the current bay) → each strand
  runs bare, 18.5° out from the forearm axis, ~12 mm into its **stop block** (Ø1.2 strand hole, 1.5 shoulder, Ø2.1
  tube grip 6 mm) → the tube bends 10° (R 15) and runs **straight**, 8.5° outward, past the modules above. Tubes of
  lower modules lie further out, so nothing crosses. Hub strand on the +dy side (hub groove plane), tensioner strand
  on −dy: same ratchet sense as the current bay, one spool part for all.
- **Face cover** (one part × 4, pinwheel): carries the 4 MR128ZZ tip bearings, held by 7 × M2 × 8 (3 pillars between
  the spools, 4 into the corner posts).
- **Corner posts** carry 4 × M3 rods (bottom cap → top plate). The **top plate** carries the wrist's two lead-screw
  modules on hollow 30 mm stands. The **transition** shell runs from there to the wrist interface.

## Swapping a tendon (after it is built)

1. Take the face cover off (7 screws): all 4 spools of that face, their strands and stops are in front of you.
2. Loosen the tensioner (12 mm hex), pull the broken strand out of the tube.
3. Push the new strand from the finger end down the tube until it comes out of the stop's 1.1 mm hole, knot it
   into the spool, click it tight with the ratchet, cover back on. No servo, level or other tendon moves.

A **servo** comes out straight through its face window (4 tab screws, reached through the window), but the tubes of
the modules below it run over that window and must be lifted aside.

## Numbers (2026-12-19)

| | |
|---|---|
| Module | strand 18.5°, stop 12.5 mm from the drum, tube 10° bend + 8.5° slant |
| Module checks | block ↔ cup 0.66, tube ↔ upper spool 2.2, ↔ upper block 0.62, ↔ next tube 1.7 mm |
| Heights (wrist frame) | levels −251.5 … −176.5, top plate −164 … −160, level 0 underside −264, bottom cap underside **−269** (current bay 251) |
| Fan to the wrist comb | mean bending **~150°** (worst 188°); closest tube centres 1.83 (tubes 2.0: they press ~0.2), tightest bend R 13.7, one tube 0.27 into a module stand |
| Friction (capstan, μ 0.15) | ~0.67 of the servo's pull reaches the joint (current bay ~0.76, radial v2 ~0.71) |
| Clash check (`check.py`) | 0 clashes; smallest gap 0.5 (hub ↔ face pocket) |

**Why the fan bends so much:** the tubes start 40–46 mm from the axis but the wrist comb is 21 × 8 mm, and the tubes
of the thumb- and little-finger faces must also go round the wrist's lead-screw modules. With the stack right
under the modules (fan 54 mm) the router could not keep the tubes apart at all (gap 1.5, R 4, into a module); 30 mm
lower it nearly works. Smoothness weights and a 60–90 mm drop did not lower the bending (the tubes must cross
over each other). The bend is the price of the outside tubes.

## Open points

- Fan: some tubes press (centres 1.83), R 13.7 < 15 somewhere, 0.27 mm into a module stand; a finer search or a slightly taller fan.
- Tube guides on the faces (the tubes are only held at the stops and the fan), transition fixing to the posts,
  wrist-module screws in the stands, servo-cable path to the bottom, a fan / vents, hollowing the corner posts.
- Not reviewed (`mechanical-design-reviewer` before anything is printed).

## Files

| File | What |
|---|---|
| `params.py` | every number (concept, frames) |
| `layout.py` | module search, slots, fan router (`--search` for the assignment), checks |
| `build.py` | CAD: `--parts` (printed parts, ~10 s), then `--asm` (assembly + display) |
| `check.py` | clash check → `out/check.json` |
| `assignment.json` | joint ↔ slot (+ which strand is on the hub), from `study/search_dz.py 30` |
| `out/view_iso.png`, `out/view_open.png` | pictures (closed / covers off: `study/open_view.py`) |
| `study/fusion_export.py` | files for the Fusion copy (`out/fusion/`: one servo unit, tube and strand curves) |
| `concept.py`, `module.py` | the first sketches (`concept.png`, `module.png`) |

Run with `uv run --no-project --python 3.12 --with cadquery --with numpy --with scipy python <file>`.
