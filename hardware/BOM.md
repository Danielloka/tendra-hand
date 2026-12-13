# Tendra Hand V1: bill of materials (shopping list)

> Written 2026-12-13. For the hand being printed now: the CadQuery palm, wrist and forearm with **Feetech HLS3606M**
> servos (`hardware/cad/palm/`, `wrist/`, `forearm/`, `fingertip/`). The firmware and the simulation still describe
> the older SCS0009 V1. Prices are **rough estimates in USD**, not quotes. Part lists per assembly come from the
> READMEs in those folders; power and wiring (section F) is a recommendation, not yet designed in the repo.

## Overview

| # | Category | Rough cost | Needed for |
|---|---|---|---|
| A | Servos (18 × HLS3606M) | ~$540, or $0 if Feetech sends them | Moving anything |
| B | Bearings | ~$40 | Spools, wrist, thumb, finger joints |
| C | Tendons, sheaths, pins, rods | ~$60 | Moving the joints |
| D | Wrist drive parts | ~$25 | The 2-axis wrist |
| E | Screws, inserts, threadlocker | ~$40 (kits) | Everything |
| F | Power and wiring | ~$70–90 | Running 18 servos safely |
| G | Electronics already owned | $0 | Control |
| H | Cooling | ~$20 | Long, hard grips (can wait) |
| I | Printing material | ~$40–90 | All printed parts |
| J | Touch-sensing fingertips | ~$300–400 | A later step, not needed for first motion |
| K | Tools (only if missing) | ~$50–100 | Assembly and tests |

**Total:** about **$300–350** with sponsored servos, about **$850** if the servos are bought. Touch fingertips add
about $300–400.

---

## A. Servos

| Qty | Part | Spec | Where it goes |
|---|---|---|---|
| 16 | **Feetech HLS3606M** | 0.59 N·m at 6 V, 4.5–7.4 V, current feedback, 25-tooth spline | Hand joints, IDs 1–16, forearm bay |
| 2 | **Feetech HLS3606M** | same | Wrist, IDs 17 and 18, lead-screw modules |
| 1–2 | HLS3606M (spare) | same | Recommended: one dead servo stops the hand |

Check that each servo comes with its horn and lead. Measure one before printing the spine and frames: horn seat
height, tab hole spacing and the M2.3 shaft thread come from the drawing, not from a real part.

## B. Bearings

| Qty | Bearing | Size (mm) | Where it goes |
|---|---|---|---|
| 18 (+2 spare) | **MR128ZZ** | 8 × 12 × 3.5 | 16 spool tip bearings in the side covers + 2 in the wrist modules |
| 4 | **MR84ZZ** | 4 × 8 × 3 | Wrist cardan lugs |
| 2 | **6700ZZ** | 10 × 15 × 4 | Thumb base, pressed into the palm |
| 2 | **MR63ZZ** | 3 × 6 × 2.5 | Thumb `cmc_rot` idlers |
| ~36 | Finger joint bearings | **check in Fusion** | 2 per joint: 4 fingers × 4 joints + thumb MCP and IP |

Small bearings are cheap in packs of 10, which also gives spares. The finger joint bearing size is not written in
the repo notes: check the Fusion "Tendra Hand V1" fingers before ordering.

## C. Tendons, sheaths, pins and rods

| Qty | Part | Spec | Where it goes |
|---|---|---|---|
| 1 spool (≥ 50 m) | **Dyneema/UHMWPE braid, 0.4 mm** | ~50–80 lb | 32 strands of ~0.5 m. Not 0.15 mm: it can snap at HLS stall (log 2026-12-10) |
| ~20 m | **PTFE tube, 1 mm ID × 2 mm OD** | (PEEK 1 × 2 fits the same bores) | 32 sheaths forearm → wrist → palm, plus spares |
| ~0.5 m | PTFE tube, 2 mm ID × 4 mm OD (Bowden tube) | | Thumb neck eyelet (Ø4) |
| 8 + spare | **18G stainless hypotube** | bent R 5 | Thumb strand guides |
| ~0.5 m | **2 mm aluminium rod**, polished | 6061 | 32 forearm turning rods (6 mm each) + 6 wrist pins |
| 8 + spare | **1.5 mm steel pins** | | DIP linkage, 2 per finger |
| 4 | **3 mm steel dowels** | ≥ 10 mm | 2 thumb `cmc_flex` pins + 2 idler axles |
| ? | Finger joint axles | match the bearings | Check in Fusion with the bearings |

If the braid wears grooves into the aluminium rods, 2 mm silver steel or stainless rod fits the same holes.

## D. Wrist drive

| Qty | Part | Spec |
|---|---|---|
| 2 | **T8 lead screw, lead 8 mm (4-start)** | 82 mm (or 100 mm cut down) |
| 2 | **T8 brass flange nut, lead 8** | must match the 8 mm lead |
| 2 | **M3 RC ball link** | 4.8 mm ball |
| 1 | M3 threaded rod | 2 pieces of ~44 mm |

## E. Screws, inserts and small items

Assortment kits are easier and cheaper than single sizes.

| Item | About | Where it goes |
|---|---|---|
| **M2 × 8 self-tapping** | ~75 | 64 forearm servo tabs + 8 wrist servo tabs |
| **M2 × 5 set screws (steel)** | 64 + spares | 4 drive pins per spool horn |
| **M2.3 × ~20 screws** | 16 + spares | Spool centre screws (check length on a real servo) |
| M2 × 6 self-tapping | 4 | Palm cover |
| M2 screws | 8 | Wrist couplers (horn pins) |
| M2.5 screws, various lengths | ~40 | Side covers, bottom plate, frames, transition |
| M3 × 8 / × 10 / × 12 | ~16 | Palm → wrist, wrist modules and dev lugs, U-joints |
| M3 × 4 set screws | 6 | Wrist couplers and collars |
| M4 × 8 set screws | 4 | Cardan axles |
| **Heat-set inserts** M3 (~20) and M4 (4) | | Wrist flange, lugs, forearm top, carriages |
| Medium threadlocker (blue) | 1 | Every set screw |
| Bearing retaining compound | 1 | Bearings pressed into printed parts |

## F. Power and wiring (recommendation)

Worst case, 18 servos stalling at 6 V draw about 18 × 1.3 A ≈ 23 A.

| Qty | Part | Note |
|---|---|---|
| 1 | **6 V, ≥ 25 A (~150 W) power supply** | Alternative: Mean Well LRS-150F-5 (5 V 26 A) trimmed up to ~5.5 V (trusted brand, a little less torque). The V0 5 V / 2 A supply is far too small |
| 1 | Main switch or **emergency-stop button** | Cuts servo power at once |
| 3 | 10 A blade fuses + holders | One per branch of 6 servos |
| 3 | 1000 µF 16 V capacitors | One per branch |
| 1 | Power distribution block / bus bar | Servo power goes here, not through the FE-URT-1 |
| ~2 m | 16–18 AWG silicone wire (red/black) | Supply → branches |
| a few | XT60 or similar connectors | |
| 3–6 | Spare or extension servo leads | Check the connector type on the delivered servos |

## G. Electronics already owned

- ESP32-S3-N16R8 + USB-C cable
- FE-URT-1 signal converter

The HLS servos need a new firmware driver (own memory table, not the SCS0009's): software only, nothing to buy.

## H. Cooling (can wait)

| Qty | Part |
|---|---|
| 1 | 40 × 40 × 10 mm **5 V fan** (e.g. Noctua NF-A4x10 5V) |
| 4 | M3 × 14 self-tapping fan screws |
| 1 | Small logic-level MOSFET module (ESP32 switches the fan) |

## I. Printing material

| Material | Amount | For |
|---|---|---|
| **PETG** | ~1 kg | Palm, forearm bay, spools, covers, fingers |
| PA-CF (optional) | ~0.5 kg | Stronger wrist parts (PETG also works) |
| TPU | small roll | Palm and fingertip pads (later) |

Print the bearing fit test ring and the spool test set before the full run.

## J. Touch-sensing fingertips (later step)

Details: `hardware/electronics/fingertip_tt5/README.md` and `research/experiments/2026-12-05-fingertip-sensor/electronics/PCB_SPEC.md`.

| Qty | Part | Note |
|---|---|---|
| 20 + 4 spare | **MLX90393SLW-ABA-011-RE** | Pad chips; thin stock at LCSC, buy at Digi-Key |
| 5 + 1 spare | **MLX90393ELW-ABA-012-RE** | Tip chips; 0 stock at LCSC, buy at Digi-Key and consign to JLC |
| 5–10 | **TT5 flex PCB**, assembled at JLCPCB | Files in `electronics/fingertip_tt5/fab/` |
| 25+ / 5+ | 100 nF / 1 µF 0402 capacitors | Only if soldering the boards yourself |
| ~25 | **N52 magnets Ø2 × 1 mm** | 5 per tip + spares |
| 1 each | **Dragon Skin 20** + **Dragon Skin 10** (trial kits) + mould release | Two-layer skin |
| 5 | Brass M1.6 screws | Board screws; never steel near the chips |
| short piece | Brass tube | Hollow DIP pin for the wires |
| 10 | M2 screws | Nail clamps |
| ~2 m | 36 AWG silicone wire, 4 colours | |
| 1 | TCA9548A breakout | I2C hub for the first hand |
| 1–2 | Adafruit 4022 MLX90393 breakout | Bench test before ordering PCBs |

## K. Tools (only what's missing)

- Soldering iron with a heat-set insert tip
- Hex keys, including a **2.5 mm ball-end** (palm screws through the open back)
- **12 mm socket or spanner** (spool tensioner hex)
- 2 mm pin punch (turning rods)
- Digital calipers
- Luggage scale or hanging weights (tendon force and friction tests)
- Sharp tube cutter

---

## Before ordering

1. **Finger joint bearings and axles:** size not documented; check in Fusion first.
2. **Thumb:** the parts above the thumb base still come from the V2 study, so its hardware may change.
3. **Order in two rounds:** first servos, a few bearings, line, PTFE and screw kits for fit tests; the rest once the
   test prints fit.

Keep this file current when a part changes in the CAD (the per-assembly lists in the folder READMEs are the source).
