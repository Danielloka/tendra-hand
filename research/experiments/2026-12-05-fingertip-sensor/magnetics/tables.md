
#### 2a. Size and gap grid, checkerboard B, all 5 magnets pressed together [sim]

| magnet, gap | rest |B_n| pad mT | rest range used | peak |B_n| at 1.5 mm press mT | range used at 1.5 mm | range used at (gap-0.5) mm | dB/dmm at 0.5 mm press | max press for 90 % of Z range, mm | skin thickness above chip mm |
|---|---|---|---|---|---|---|---|---|
| Ø2x1 g2 | 28.3 | 63 % | 168.9 | 376 % | 376 % | 52.1 | 0.35 | 4.0 |
| Ø2x1 g2.5 | 18.0 | 40 % | 85.8 | 191 % | 376 % | 27.1 | 0.85 | 4.5 |
| Ø2x1 g3 | 11.9 | 26 % | 47.4 | 106 % | 376 % | 15.3 | 1.35 | 5.0 |
| Ø2x1 g3.5 | 8.1 | 18 % | 28.3 | 63 % | 377 % | 9.3 | 1.85 | 5.5 |
| Ø3x1 g2 | 52.3 | 116 % | 209.7 | 467 % | 467 % | 73.3 | 0.00 | 4.0 |
| Ø3x1 g2.5 | 34.8 | 77 % | 129.8 | 289 % | 467 % | 43.7 | 0.20 | 4.5 |
| Ø3x1 g3 | 23.7 | 53 % | 81.2 | 181 % | 468 % | 27.0 | 0.70 | 5.0 |
| Ø3x1 g3.5 | 16.4 | 38 % | 52.2 | 116 % | 468 % | 17.3 | 1.20 | 5.5 |
| Ø2x2 g2 | 40.3 | 90 % | 216.6 | 482 % | 482 % | 67.4 | 0.00 | 5.0 |
| Ø2x2 g2.5 | 26.0 | 58 % | 114.2 | 254 % | 482 % | 36.4 | 0.50 | 5.5 |
| Ø2x2 g3 | 17.4 | 39 % | 65.3 | 145 % | 482 % | 21.2 | 1.00 | 6.0 |
| Ø2x2 g3.5 | 12.2 | 28 % | 39.9 | 89 % | 482 % | 13.1 | 1.50 | 6.5 |
| Ø3x1.5 g2 | 66.3 | 148 % | 259.5 | 577 % | 577 % | 89.8 | 0.00 | 4.5 |
| Ø3x1.5 g2.5 | 44.4 | 99 % | 161.4 | 359 % | 578 % | 54.2 | 0.00 | 5.0 |
| Ø3x1.5 g3 | 30.4 | 68 % | 101.9 | 227 % | 578 % | 33.8 | 0.40 | 5.5 |
| Ø3x1.5 g3.5 | 21.1 | 49 % | 66.0 | 147 % | 578 % | 21.8 | 0.90 | 6.0 |

Gain 0, RES 0 limits (Z ±44.9 mT). 'gap-0.5' = magnet pressed to 0.5 mm from the chip top (practical stop). >100 % = saturated. Skin thickness = gap + magnet length + 1 mm cover.

#### 1 [baseline]. Rest field at each sensor, Ø2x1 g2.5 N52 [sim]

| polarity | sensor | B_x mT | B_inplane mT | B_normal mT | % of range used (gain 0) |
|---|---|---|---|---|---|
| A all same | m1(-3,10) | 1.8 | 2.0 | 16.4 | 37 % |
|  | m2(+3,10) | -1.8 | 2.0 | 16.4 | 37 % |
|  | m3(-3,16) | 2.4 | -0.8 | 16.2 | 36 % |
|  | m4(+3,16) | -2.4 | -0.8 | 16.2 | 36 % |
|  | tip | 0.0 | -1.7 | 15.3 | 34 % |
| B checker, tip=m4 | m1(-3,10) | -1.0 | -0.9 | 17.6 | 39 % |
|  | m2(+3,10) | -1.2 | 1.3 | -17.8 | 40 % |
|  | m3(-3,16) | 1.7 | -0.1 | -18.0 | 40 % |
|  | m4(+3,16) | 0.5 | 2.0 | 17.4 | 39 % |
|  | tip | 1.3 | -0.0 | 17.4 | 39 % |
| C rows alternate, tip opp. top row | m1(-3,10) | 1.2 | -1.6 | 17.6 | 39 % |
|  | m2(+3,10) | -1.2 | -1.6 | 17.6 | 39 % |
|  | m3(-3,16) | -0.5 | -0.8 | -17.9 | 40 % |
|  | m4(+3,16) | 0.5 | -0.8 | -17.9 | 40 % |
|  | tip | -0.0 | 1.6 | 18.5 | 41 % |
| D columns alternate, tip=+ | m1(-3,10) | -1.7 | 1.3 | 17.6 | 39 % |
|  | m2(+3,10) | -1.8 | -0.9 | -17.7 | 39 % |
|  | m3(-3,16) | -1.2 | -0.1 | 17.3 | 39 % |
|  | m4(+3,16) | -2.4 | 2.0 | -17.9 | 40 % |
|  | tip | -1.6 | -0.0 | 17.4 | 39 % |

All 5 magnets present. Range used = max over axes of |B|/limit; limits at GAIN_SEL=0, RES=0: XY ±24.6 mT, Z ±44.9 mT [datasheet-derived]. 'normal' = chip Z axis (chip faces its magnet).

#### 2 [baseline]. Normal press, checkerboard B, Ø2x1 g2.5 [sim]

| press mm | m1 alone: |B_n| at own sensor mT | range used | all 5 pressed: max |B_n| mT | range used |
|---|---|---|---|---|
| 0 | 17.6 | 40 % | 18.0 | 40 % |
| 0.5 | 27.5 | 61 % | 28.4 | 63 % |
| 1 | 45.9 | 102 % | 47.4 | 106 % |
| 1.5 | 83.6 | 186 % | 85.8 | 191 % |
| 1.8 | 125.1 | 278 % | 127.7 | 284 % |
| 2 | 166.2 | 370 % | 169.0 | 376 % |
| 2.5 | 338.6 | 754 % | 342.1 | 761 % |

Above 100 % the sensor saturates at gain 0 (clipped, still monotone but no longer linear).

#### 2c [baseline]. Crosstalk matrix: |dB| mT at sensor (column) when ONE magnet (row) moves 1 mm toward its chip [sim]

| pressed \ sensor | m1(-3,10) | m2(+3,10) | m3(-3,16) | m4(+3,16) | tip |
|---|---|---|---|---|---|
| m1(-3,10) | 28.32 | 0.50 | 0.50 | 0.15 | 0.05 |
| m2(+3,10) | 0.50 | 28.32 | 0.15 | 0.50 | 0.05 |
| m3(-3,16) | 0.50 | 0.15 | 28.32 | 0.50 | 0.43 |
| m4(+3,16) | 0.15 | 0.50 | 0.50 | 28.32 | 0.43 |
| tip | 0.05 | 0.05 | 0.39 | 0.39 | 28.32 |

Field is linear in each magnet's moment, so this matrix does NOT depend on the polarity pattern (only signs flip).

#### 1 [recommended]. Rest field at each sensor, Ø2x1 g3.5 N52 [sim]

| polarity | sensor | B_x mT | B_inplane mT | B_normal mT | % of range used (gain 0) |
|---|---|---|---|---|---|
| A all same | m1(-3,10) | 1.7 | 1.8 | 8.1 | 18 % |
|  | m2(+3,10) | -1.7 | 1.8 | 8.1 | 18 % |
|  | m3(-3,16) | 2.2 | -0.6 | 8.1 | 18 % |
|  | m4(+3,16) | -2.2 | -0.6 | 8.1 | 18 % |
|  | tip | 0.0 | -2.3 | 6.4 | 14 % |
| B checker, tip=m4 | m1(-3,10) | -0.8 | -0.7 | 8.0 | 18 % |
|  | m2(+3,10) | -1.0 | 1.1 | -8.0 | 18 % |
|  | m3(-3,16) | 1.5 | 0.1 | -8.1 | 18 % |
|  | m4(+3,16) | 0.3 | 1.9 | 7.9 | 18 % |
|  | tip | 1.6 | -0.0 | 8.2 | 18 % |
| C rows alternate, tip opp. top row | m1(-3,10) | 1.0 | -1.4 | 8.3 | 19 % |
|  | m2(+3,10) | -1.0 | -1.4 | 8.3 | 19 % |
|  | m3(-3,16) | -0.3 | -0.6 | -8.5 | 19 % |
|  | m4(+3,16) | 0.3 | -0.6 | -8.5 | 19 % |
|  | tip | -0.0 | 2.1 | 8.9 | 20 % |
| D columns alternate, tip=+ | m1(-3,10) | -1.5 | 1.1 | 8.3 | 19 % |
|  | m2(+3,10) | -1.7 | -0.7 | -8.4 | 19 % |
|  | m3(-3,16) | -1.0 | 0.1 | 8.3 | 18 % |
|  | m4(+3,16) | -2.2 | 1.9 | -8.5 | 19 % |
|  | tip | -1.9 | -0.0 | 8.2 | 18 % |

All 5 magnets present. Range used = max over axes of |B|/limit; limits at GAIN_SEL=0, RES=0: XY ±24.6 mT, Z ±44.9 mT [datasheet-derived]. 'normal' = chip Z axis (chip faces its magnet).

#### 2 [recommended]. Normal press, checkerboard B, Ø2x1 g3.5 [sim]

| press mm | m1 alone: |B_n| at own sensor mT | range used | all 5 pressed: max |B_n| mT | range used |
|---|---|---|---|---|
| 0 | 8.0 | 18 % | 8.2 | 18 % |
| 0.5 | 11.4 | 25 % | 11.9 | 26 % |
| 1 | 17.1 | 38 % | 17.9 | 40 % |
| 1.5 | 26.9 | 60 % | 28.3 | 63 % |
| 1.8 | 36.5 | 81 % | 38.3 | 85 % |
| 2 | 45.4 | 101 % | 47.4 | 106 % |
| 2.5 | 83.1 | 185 % | 85.9 | 191 % |
| 3 | 165.6 | 369 % | 169.2 | 377 % |

Above 100 % the sensor saturates at gain 0 (clipped, still monotone but no longer linear).

#### 2c [recommended]. Crosstalk matrix: |dB| mT at sensor (column) when ONE magnet (row) moves 1 mm toward its chip [sim]

| pressed \ sensor | m1(-3,10) | m2(+3,10) | m3(-3,16) | m4(+3,16) | tip |
|---|---|---|---|---|---|
| m1(-3,10) | 9.13 | 0.38 | 0.38 | 0.13 | 0.06 |
| m2(+3,10) | 0.38 | 9.13 | 0.13 | 0.38 | 0.06 |
| m3(-3,16) | 0.38 | 0.13 | 9.13 | 0.38 | 0.54 |
| m4(+3,16) | 0.13 | 0.38 | 0.38 | 9.13 | 0.54 |
| tip | 0.05 | 0.05 | 0.43 | 0.43 | 9.13 |

Field is linear in each magnet's moment, so this matrix does NOT depend on the polarity pattern (only signs flip).

#### 3 [recommended]. Shear sensitivity at the own sensor, 0.2 mm pressed, Ø2x1 g3.5, one magnet moving [sim]

| magnet | shear dir | dBx/dmm @0 | dB_inpl/dmm @0 | dBn/dmm @0 | dBx avg 0-1 mm | dB_inpl avg | dBn avg | 1-sigma resolution µm (3 µT noise) |
|---|---|---|---|---|---|---|---|---|
| m1(-3,10) | X | 3.27 | 0.00 | -0.15 | 2.88 | -0.00 | -1.37 | 0.92 |
| m1(-3,10) | Z / tangent | 0.00 | 3.27 | -0.15 | -0.00 | 2.88 | -1.37 | 0.92 |
| tip | X | 3.27 | -0.00 | -0.15 | 2.88 | -0.00 | -1.37 | 0.92 |
| tip | Z / tangent | 0.00 | 3.27 | -0.15 | -0.00 | 2.88 | -1.37 | 0.92 |

mT per mm. Noise is an [assumption] (3 µT RMS in-plane, 5 µT on Z at gain 0, fast filter). The magnitude is the same for any polarity pattern (single-magnet effect); neighbours add at most the ~2 % crosstalk of table 2c.

#### 5a [baseline]. Pinch (other tip pad-to-pad, both skins 1 mm compressed), same pattern family on both tips, Ø2x1 g2.5 [sim]

| our polarity | other tip | worst extra |B| over ±3 mm offsets, mT | spread over offsets, mT (cannot be tared) |
|---|---|---|---|
| A all same | same pattern | 5.17 | 2.70 |
|  | inverted | 5.17 | 2.70 |
|  | x-mirrored | 5.17 | 2.70 |
| B checker, tip=m4 | same pattern | 4.30 | 4.10 |
|  | inverted | 4.30 | 4.10 |
|  | x-mirrored | 4.30 | 4.10 |
| C rows alternate, tip opp. top row | same pattern | 4.99 | 3.00 |
|  | inverted | 4.99 | 3.00 |
|  | x-mirrored | 4.99 | 3.00 |
| D columns alternate, tip=+ | same pattern | 5.04 | 3.02 |
|  | inverted | 5.04 | 3.02 |
|  | x-mirrored | 5.04 | 3.02 |

Other tip = identical hardware rotated 180° about Z (its X is mirrored). Offsets = 9 shifts of the other tip in X and Z (0, ±3 mm). Global polarity inversion of the other tip only flips signs, so 'inverted' equals 'same' in magnitude by linearity.

#### 5b [baseline]. Best and worst partner patterns for the other tip (all 16, sorted by spread, mT) Ø2x1 g2.5 [sim]

| our polarity | best partner (spread, worst) | second best | worst partner |
|---|---|---|---|
| A all same | +++++: spread 2.70, worst 5.17 | ++++-: 2.85, 5.56 | +--+-: 4.10, 4.30 |
| B checker, tip=m4 | +++++: spread 2.70, worst 5.17 | ++++-: 2.85, 5.56 | +--++: 4.10, 4.30 |
| C rows alternate, tip opp. top row | +++++: spread 2.70, worst 5.17 | ++++-: 2.85, 5.56 | +--+-: 4.10, 4.30 |
| D columns alternate, tip=+ | +++++: spread 2.70, worst 5.17 | ++++-: 2.85, 5.56 | +--+-: 4.10, 4.30 |

Pattern letters = (m1 m2 m3 m4 tip), '+' = N pole pointing out of the skin.

#### 6 [baseline]. Steel plate touching the skin, Ø2x1 g2.5 [sim]

| polarity | pad plate at 0 N: false |dB| mT | = % of a 1 N press | pad plate while pressed 1 N: false |dB| mT | = % of 1 N | tip plate (normal to tip axis) at 0 N: mT | = % of 1 N | 1 N signal mT |
|---|---|---|---|---|---|---|---|
| A all same | 3.64 | 14 % | 5.15 | 19 % | 2.54 | 9 % | 26.6 |
| B checker, tip=m4 | 2.34 | 8 % | 4.28 | 15 % | 2.72 | 10 % | 28.5 |
| C rows alternate, tip opp. top row | 3.06 | 11 % | 4.97 | 18 % | 2.83 | 10 % | 28.0 |
| D columns alternate, tip=+ | 3.11 | 11 % | 5.02 | 18 % | 2.72 | 10 % | 27.8 |

Image rule: a mu->infinity half-space acts like an electrostatic conductor for magnetic charge, so the image of a magnet is its mirror with the polarity sign FLIPPED (opposite charge; the same-sign rule belongs to mu->0). Equivalent: normal moment component kept, tangential component reversed. 1 N = 0.99 mm of compression with k = 1.01 N/mm (Ecoflex 00-30, E 70 kPa, 6x6 mm taxel, 2.5 mm layer) [assumption]. Real steel (finite mu, thin sheet, saturating) gives equal or smaller values, so this is an upper bound.

#### 6b [baseline]. Reference sensor at (0, +3, 13): what it sees [sim]

| polarity | own magnets at rest, µT | touching steel plate (pad), false µT | worst pad sensor, same plate, mT | reference / pad sensor |
|---|---|---|---|---|
| A all same | 1773 | 844 | 3.64 | 23.2 % |
| B checker, tip=m4 | 339 | 46 | 2.34 | 2.0 % |
| C rows alternate, tip opp. top row | 491 | 268 | 3.06 | 8.8 % |
| D columns alternate, tip=+ | 794 | 308 | 3.11 | 9.9 % |

The steel disturbance is the field of the magnets' own images, strong at the pad, weak 10 mm deeper. The reference would cancel a UNIFORM outside field (earth, far magnets) but only sees a few percent of the steel effect.

#### 4 [same for every gap: magnet positions are fixed by the surface]. Far field of one fingertip (5 magnets), Ø2x1 g3.5 [sim]

| polarity | net moment mA·m² | 10 mm max µT | 10 mm mean | 20 mm max µT | 20 mm mean | 30 mm max µT | 30 mm mean | neighbour finger (20 mm in X) max µT |
|---|---|---|---|---|---|---|---|---|
| A all same | 16.38 | 2187 | 1066 | 392 | 180 | 116 | 60 | 224 |
| B checker, tip=m4 | 3.58 | 806 | 374 | 89 | 41 | 26 | 13 | 54 |
| C rows alternate, tip opp. top row | 3.58 | 1028 | 481 | 110 | 53 | 32 | 15 | 55 |
| D columns alternate, tip=+ | 3.58 | 1109 | 576 | 135 | 60 | 35 | 17 | 114 |

Distances are measured from the nearest magnet centre. One Ø2x1 N52 magnet has a moment of 3.6 mA·m². For comparison the Earth's field is ~50 µT.

#### 5a [recommended]. Pinch (other tip pad-to-pad, both skins 1 mm compressed), same pattern family on both tips, Ø2x1 g3.5 [sim]

| our polarity | other tip | worst extra |B| over ±3 mm offsets, mT | spread over offsets, mT (cannot be tared) |
|---|---|---|---|
| A all same | same pattern | 3.62 | 1.67 |
|  | inverted | 3.62 | 1.67 |
|  | x-mirrored | 3.62 | 1.67 |
| B checker, tip=m4 | same pattern | 2.35 | 2.18 |
|  | inverted | 2.35 | 2.18 |
|  | x-mirrored | 2.35 | 2.18 |
| C rows alternate, tip opp. top row | same pattern | 3.07 | 1.78 |
|  | inverted | 3.07 | 1.78 |
|  | x-mirrored | 3.07 | 1.78 |
| D columns alternate, tip=+ | same pattern | 3.13 | 1.92 |
|  | inverted | 3.13 | 1.92 |
|  | x-mirrored | 3.13 | 1.92 |

Other tip = identical hardware rotated 180° about Z (its X is mirrored). Offsets = 9 shifts of the other tip in X and Z (0, ±3 mm). Global polarity inversion of the other tip only flips signs, so 'inverted' equals 'same' in magnitude by linearity.

#### 5b [recommended]. Best and worst partner patterns for the other tip (all 16, sorted by spread, mT) Ø2x1 g3.5 [sim]

| our polarity | best partner (spread, worst) | second best | worst partner |
|---|---|---|---|
| A all same | +++-+: spread 1.57, worst 3.30 | ++-++: 1.57, 3.30 | +--+-: 2.18, 2.35 |
| B checker, tip=m4 | ++-++: spread 1.57, worst 3.30 | +++-+: 1.57, 3.30 | +--+-: 2.18, 2.35 |
| C rows alternate, tip opp. top row | +++-+: spread 1.57, worst 3.30 | ++-++: 1.57, 3.30 | +--+-: 2.18, 2.35 |
| D columns alternate, tip=+ | ++-++: spread 1.57, worst 3.30 | +++-+: 1.57, 3.30 | +--+-: 2.18, 2.35 |

Pattern letters = (m1 m2 m3 m4 tip), '+' = N pole pointing out of the skin.

#### 6 [recommended]. Steel plate touching the skin, Ø2x1 g3.5 [sim]

| polarity | pad plate at 0 N: false |dB| mT | = % of a 1 N press | pad plate while pressed 1 N: false |dB| mT | = % of 1 N | tip plate (normal to tip axis) at 0 N: mT | = % of 1 N | 1 N signal mT |
|---|---|---|---|---|---|---|---|
| A all same | 2.73 | 33 % | 3.62 | 44 % | 1.65 | 20 % | 8.1 |
| B checker, tip=m4 | 1.34 | 14 % | 2.34 | 24 % | 1.77 | 20 % | 9.4 |
| C rows alternate, tip opp. top row | 1.99 | 21 % | 3.05 | 33 % | 1.84 | 19 % | 9.1 |
| D columns alternate, tip=+ | 2.05 | 22 % | 3.12 | 33 % | 1.77 | 20 % | 9.0 |

Image rule: a mu->infinity half-space acts like an electrostatic conductor for magnetic charge, so the image of a magnet is its mirror with the polarity sign FLIPPED (opposite charge; the same-sign rule belongs to mu->0). Equivalent: normal moment component kept, tangential component reversed. 1 N = 0.99 mm of compression with k = 1.01 N/mm (Ecoflex 00-30, E 70 kPa, 6x6 mm taxel, 2.5 mm layer) [assumption]. Real steel (finite mu, thin sheet, saturating) gives equal or smaller values, so this is an upper bound.

#### 6b [recommended]. Reference sensor at (0, +3, 13): what it sees [sim]

| polarity | own magnets at rest, µT | touching steel plate (pad), false µT | worst pad sensor, same plate, mT | reference / pad sensor |
|---|---|---|---|---|
| A all same | 1773 | 844 | 2.73 | 30.9 % |
| B checker, tip=m4 | 339 | 46 | 1.34 | 3.5 % |
| C rows alternate, tip opp. top row | 491 | 268 | 1.99 | 13.5 % |
| D columns alternate, tip=+ | 794 | 308 | 2.05 | 15.0 % |

The steel disturbance is the field of the magnets' own images, strong at the pad, weak 10 mm deeper. The reference would cancel a UNIFORM outside field (earth, far magnets) but only sees a few percent of the steel effect.

#### 7 [recommended]. All 16 polarity patterns (m1 m2 m3 m4 tip), sorted by steel false signal, Ø2x1 g3.5 [sim]

| pattern | 20 mm far field µT | steel (pad) % of 1 N | pinch spread mT (same-pattern partner) | max rest |B| mT |
|---|---|---|---|---|
| +--++ | 87 | 13.9 % | 2.18 | 8.4 |
| +--+- | 88 | 13.9 % | 2.18 | 8.4 |
| ++--+ | 108 | 21.4 % | 1.78 | 9.1 |
| ++--- | 123 | 21.9 % | 1.86 | 8.8 |
| +-+-+ | 132 | 22.0 % | 1.92 | 9.0 |
| +-+-- | 128 | 22.0 % | 1.92 | 9.0 |
| +---- | 249 | 27.7 % | 1.64 | 8.7 |
| +-+++ | 222 | 27.7 % | 1.64 | 8.7 |
| +++-+ | 229 | 27.7 % | 1.57 | 8.7 |
| ++-++ | 246 | 27.7 % | 1.57 | 8.7 |
| +++-- | 179 | 29.5 % | 1.98 | 9.0 |
| ++-+- | 180 | 29.5 % | 1.98 | 9.0 |
| +---+ | 172 | 29.5 % | 1.94 | 9.7 |
| +-++- | 177 | 29.5 % | 1.94 | 9.7 |
| +++++ | 378 | 33.4 % | 1.67 | 8.5 |
| ++++- | 328 | 35.1 % | 1.78 | 10.3 |

#### 9. MLX90393 GAIN_SEL choice (RES=0), Ø2x1 g3.5, checker B [sim + datasheet]

| GAIN_SEL | XY µT/LSB | Z µT/LSB | XY full scale mT | Z full scale mT | range used at 1.5 mm press | range used at 1.8 mm press (hard stop 1.7 mm above chip) | fits (<95 %)? |
|---|---|---|---|---|---|---|---|
| 7 | 0.161 | 0.294 | 5.3 | 9.6 | 294 % | 397 % | no |
| 6 | 0.200 | 0.365 | 6.6 | 12.0 | 237 % | 320 % | no |
| 5 | 0.250 | 0.457 | 8.2 | 15.0 | 189 % | 256 % | no |
| 4 | 0.300 | 0.548 | 9.8 | 18.0 | 158 % | 213 % | no |
| 3 | 0.376 | 0.687 | 12.3 | 22.5 | 126 % | 170 % | no |
| 2 | 0.451 | 0.824 | 14.8 | 27.0 | 105 % | 142 % | no |
| 1 | 0.601 | 1.097 | 19.7 | 36.0 | 79 % | 106 % | no |
| 0 | 0.751 | 1.371 | 24.6 | 44.9 | 63 % | 85 % | yes |

Sensitivities are from the Melexis table (0.161 µT/LSB at GAIN_SEL=7; the others are the table values as I remember them, ±7 %: check with the real datasheet). Z ≈ 1.83x coarser than XY. Full scale = 32768 LSB x sensitivity. RES=0 keeps the 16-bit full scale; RES 1-3 lower the range further.

#### 6c [recommended]. Steel plate in front of the pad: false |dB| (µT) at the worst pad sensor vs distance from the skin, Ø2x1 g3.5 [sim]

| distance mm | A all same µT | B checker µT |
|---|---|---|
| 0 | 2732 | 1340 |
| 1 | 1693 | 511 |
| 2 | 1123 | 228 |
| 4 | 560 | 71 |
| 6 | 316 | 35 |
| 8 | 194 | 21 |
| 12 | 88 | 10 |
| 16 | 46 | 5 |
| 24 | 17 | 2 |

3x noise is about 15 µT (assumption), 1 N press is about 9400 µT.

#### 9b [recommended]. If the TMAG5273 is used instead: peak axis field vs its ranges [sim + datasheet]

| press mm | max normal mT | max in-plane mT | of ±40 mT (A1) | of ±80 mT (A1) | of ±133 mT (A2) |
|---|---|---|---|---|---|
| 0 | 8.2 | 1.9 | 21 % | 10 % | 6 % |
| 1.0 | 17.9 | 2.3 | 45 % | 22 % | 13 % |
| 1.5 | 28.3 | 2.6 | 71 % | 35 % | 21 % |
| 1.8 | 38.3 | 2.8 | 96 % | 48 % | 29 % |
| 2.0 | 47.4 | 2.9 | 119 % | 59 % | 36 % |

TMAG5273 A1: ±40 / ±80 mT, A2: ±133 / ±266 mT, same range on all three axes (TI datasheet SLYS045).

#### 10. Positions for the CAD (fingertip frame, mm) [sim geometry]

| config | sensor | chip top centre | magnet centre | outward normal |
|---|---|---|---|---|
| Ø2x1 g2.5 | m1(-3,10) | -3.00, -4.50, 10.00 | -3.00, -7.50, 10.00 | 0.000, -1.000, 0.000 |
| Ø2x1 g2.5 | m2(+3,10) | 3.00, -4.50, 10.00 | 3.00, -7.50, 10.00 | 0.000, -1.000, 0.000 |
| Ø2x1 g2.5 | m3(-3,16) | -3.00, -4.50, 16.00 | -3.00, -7.50, 16.00 | 0.000, -1.000, 0.000 |
| Ø2x1 g2.5 | m4(+3,16) | 3.00, -4.50, 16.00 | 3.00, -7.50, 16.00 | 0.000, -1.000, 0.000 |
| Ø2x1 g2.5 | tip | 0.00, -2.75, 20.93 | 0.00, -4.25, 23.53 | 0.000, -0.500, 0.866 |
| Ø2x1 g3.5 | m1(-3,10) | -3.00, -3.50, 10.00 | -3.00, -7.50, 10.00 | 0.000, -1.000, 0.000 |
| Ø2x1 g3.5 | m2(+3,10) | 3.00, -3.50, 10.00 | 3.00, -7.50, 10.00 | 0.000, -1.000, 0.000 |
| Ø2x1 g3.5 | m3(-3,16) | -3.00, -3.50, 16.00 | -3.00, -7.50, 16.00 | 0.000, -1.000, 0.000 |
| Ø2x1 g3.5 | m4(+3,16) | 3.00, -3.50, 16.00 | 3.00, -7.50, 16.00 | 0.000, -1.000, 0.000 |
| Ø2x1 g3.5 | tip | 0.00, -2.25, 20.07 | 0.00, -4.25, 23.53 | 0.000, -0.500, 0.866 |

Outer pad surface fixed at y = -9.0; tip surface point at (0, -5.0, 24.83) with normal (0, -0.5, 0.866); chip top = surface - (gap + L + 1 mm cover) along the normal.
