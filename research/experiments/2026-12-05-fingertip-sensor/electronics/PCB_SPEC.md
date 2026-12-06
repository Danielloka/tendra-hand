# Fingertip electronics specification (flex PCB, wiring, hub)

*Spec, 2026-12-05. Scope: the sensing fingertip "TT5" = 4 pad taxels (2 x 2) + 1 tip taxel, all on ONE I2C bus per finger. Mechanics: `hardware/cad/fingertip/README.md`. Plan: `../PLAN.md`. Background: `research/references/hands/magnetic-fingertip.md`.*

Tags: **[datasheet]** = read in the datasheet PDF today (MLX90393 rev 012, 18-Nov-2025; TMAG5273 rev C, Apr-2026). **[web]** = from a distributor or JLCPCB web page or search summary, snapshot of today, re-check before ordering. **[estimate]** = my calculation, to be verified on the bench. **[check]** = not confirmed, must be looked up.

Fingertip frame (same as the CAD): X = DIP axis, -Y = palm pad, +Z = toward the tip. Chips on the pad face -Y.

---

## 0. Summary (decisions)

| Item | Decision |
|---|---|
| Pad chips (4) | **MLX90393 `xLW-ABA-011-RE`** (QFN-16 3x3x1 mm), A0/A1 strapped to give **0x0C, 0x0D, 0x0E, 0x0F** |
| Tip chip (1) | **MLX90393 `xLW-ABA-012-RE`**, A0 = A1 = GND, address **0x10**. Same chip family, same driver, same calibration code, thinner (1.0 mm) than a SOT-23. Fallback if -012 is out of stock: **TMAG5273A1** (address 0x35) |
| Optional 6th (reference) chip | MLX90393 `-013` (0x14), on the tail, far from magnets and servos. Decide after the interference test |
| Board | One **2-layer flex, 0.11 mm total**, FR4 stiffener 0.2 mm under the chip areas (pad section, tip tab, solder pads). Fallback: two rigid 0.6 mm FR4 boards |
| Wires through the finger | **4 wires**: 3V3, GND, SDA, SCL (36 AWG silicone). INT not wired to the palm |
| Bus speed | **400 kHz** (the MLX90393 maximum). No buffer needed for ~0.15 m |
| Hub | Bench / first hand: **TCA9548A on the ESP32-S3 second I2C port** (~125 Hz per finger, ~200 Hz if the load is split over both ports). Full hand and slip work: **RP2040 palm hub, one I2C bus per finger** (~400-490 Hz per finger) |
| Blocker | **MLX90393 stock is thin at LCSC/JLCPCB** (see 1.4). Plan to buy chips at Digikey and send them to the assembler (consigned) or hand-solder the first boards |

---

## 1. MLX90393

### 1.1 Addressing [datasheet, Table 1, Table 14 and section 15]

The 7-bit address = 5 bits set at the factory by the **ordering code** + 2 bits from the **A1 A0 pins** (A0 = bit 0, A1 = bit 1; pin tied to GND = 0, tied to VDD = 1).

| Ordering code (QFN-16 "LW") | 5 MSBs | Possible 7-bit addresses (A1 A0 = 00, 01, 10, 11) |
|---|---|---|
| `MLX90393xLW-ABA-011-RE` | 0x03 | 0x0C, 0x0D, 0x0E, 0x0F |
| `MLX90393xLW-ABA-012-RE` | 0x04 | 0x10, 0x11, 0x12, 0x13 |
| `MLX90393xLW-ABA-013-RE` | 0x05 | 0x14, 0x15, 0x16, 0x17 |
| `MLX90393xLW-ABA-014-RE` | 0x06 | 0x18, 0x19, 0x1A, 0x1B |

- `x` = temperature grade: **S** (-20..85 C) or **E** (-40..85 C). Either works for us.
- So **yes, a 5th chip with another code shares the bus**: one `-011` x4 + one `-012` gives 0x0C-0x0F + 0x10. The datasheet itself says up to 16 sensors per bus this way.
- **UTDFN-8 (2.5 x 2 mm, "LQ")**: no A0/A1 pins, **fixed** address: `LQ-ABA-011` = **0x10**, `LQ-ABA-014` = 0x18 (rev-012 table is garbled in the PDF text, **[check]** the -014 value). Useful as a tiny tip chip, but only one per bus.
- `-1xx` option codes (e.g. `ELW-ABA-111`) = "thin IMC", magnetic saturation onset **25 mT instead of 50 mT**: more sensitive, saturates sooner. We want the standard `-0xx` (50 mT) because our field target is 11-45 mT.
- Note: datasheet rev 012 text says the default UTDFN address changed from 0x0C to 0x10. Some breakouts (Adafruit) ship at 0x18; read the code on the chip.

### 1.2 Electrical and timing [datasheet unless noted]

| Item | Value |
|---|---|
| Package QFN-16 | **3 x 3 x 1 mm** (body 2.9-3.1 x 2.9-3.1; height nominal 1.0 mm, wettable flanks) |
| **Sensing point** | Hall plates are in the **centre of the die, which is in the centre of the package** (section 18.1.1). Height above the PCB: not given; **[estimate] ~0.4 mm above the package bottom** (die sits on the exposed pad) |
| Supply VDD | 2.2-3.6 V. VDD_IO 1.65 (app diagram: 1.71 V) up to VDD. **Tie VDD_IO = VDD = 3V3** |
| Current | Order of 1.5-2 mA during conversion per chip, ~100 uA at 10 Hz (table is garbled in the PDF text; **[check]**). 5 chips in continuous burst ~ 10 mA per finger, ~50 mA for the hand [estimate] |
| I2C | Up to **400 kHz** (fast mode) |
| Field range | 5-50 mT, programmable gain (GAIN_SEL 0-7) and resolution (RES 0-3) |
| Sensitivity examples (HALLCONF 0xC, 25 C) | GAIN 7, RES 0: 0.150 uT/LSB XY, 0.242 uT/LSB Z. GAIN 0, RES 0: 0.751 / 1.210. RES 1 doubles the step (and gives more headroom). 16-bit output |
| Conversion time for XYZ (TCONV, OSR2 = 0) | OSR 0 / DIG_FILT 0: **1.27 ms** (717 Hz max ODR). DIG_FILT 1: 1.46 ms (623 Hz). **DIG_FILT 2: 1.84 ms (493 Hz)**. DIG_FILT 3: 2.61 ms (348 Hz). DIG_FILT 4: 4.15 ms (219 Hz). More filtering = less noise |
| Modes | Single measurement (SM), **burst (SB)** (chip converts by itself), wake-on-change (WOC); read with RM. INT pins: pin 1 `INT`, pin 7 `INT/TRIG` (data-ready / trigger) |

### 1.3 Max rate on one bus [estimate, from the datasheet numbers above]

One XYZ read in burst mode (SB running): START, addr+W, RM command, RESTART, addr+R, status byte, 6 data bytes = ~100 bit-times = **~0.25 ms at 400 kHz, ~0.3 ms with driver overhead**.

- 5 chips on one bus: 5 x 0.3 = **1.5 ms per full finger scan** -> bus limit ~**650 Hz**.
- The chips themselves: at DIG_FILT 2 they update at 493 Hz, at DIG_FILT 3 at 348 Hz. So the finger runs at **~350-490 Hz**, chip-limited, which meets the 200-400 Hz goal.
- 20-25 chips through one mux on one port: 5 fingers x 1.5 ms + 5 mux writes (~0.05 ms each) = **~7.8 ms -> ~128 Hz per finger**. Splitting the fingers over the S3's two I2C ports (3 + 2): **~210 Hz per finger**.
- SPI would be faster (10 MHz) but needs a chip-select wire per chip: not an option for 4 wires.

### 1.4 What is buyable [web, snapshot 2026-12-05, re-check]

| Part | Where | Note |
|---|---|---|
| `MLX90393SLW-ABA-011-RE` (QFN-16, 0x0C-0F) | LCSC **C2649492**; Digikey 5031684 | LCSC stock figure not seen. Candidate for the pad chips |
| `MLX90393ELW-ABA-011-RE` | LCSC **C2654971** | ~39 pcs seen, ~$2.1. Too few for 20+ chips |
| `MLX90393ELW-ABA-012-RE` (0x10-13) | LCSC **C3716135** (stock 0 seen); Digikey 6605148 (~11.5k seen) | Buy at Digikey |
| `MLX90393SLW-ABA-012-RE` | LCSC C2152972 | stock not seen |
| `-013`, `-014` | not found in stock lists | **[check]**; the optional reference chip may need to be a TMAG5273 |
| `MLX90393SLQ-ABA-011-RE` (UTDFN-8, fixed 0x10) | LCSC **C1856300** (~340-390 pcs, ~$3.4); Digikey 11506923 (~3.8k in one region, 16 wk lead time on another) | Alternative tip chip, 2.5 x 2 mm |
| Mouser | only the `-SP` (cut tape) variants seen | `-SP` and `-RE` are the same chip, different packing |

Price is ~$2-3.5 per chip, so the 5 chips of a board cost ~$10-17 [web]. **Conclusion: order the first 10 boards' chips (50 + spares) from Digikey, not through JLCPCB's catalogue.**

---

## 2. Tip chip: TMAG5273 or MLX90393-012?

### 2.1 TMAG5273 facts [datasheet, Table 6-2]

| Variant | Default I2C 7-bit address | Range |
|---|---|---|
| TMAG5273**A**1 / A2 | **0x35** | x1: +-40 / +-80 mT, x2: **+-133 / +-266 mT** (selected by register) |
| B1 / B2 | 0x22 | same |
| C1 / C2 | 0x78 | same |
| D1 / D2 | 0x44 | same |

- The address can also be changed after power-up through the I2C_ADDRESS register (needs the default address at every boot).
- Package **SOT-23-6 (DBV), 2.9 x 2.8 mm incl. pins**; height **~1.45 mm max [check the package drawing, not read]**. Pins: 1 SCL, 2 GND, 3 GND (TEST), 4 VCC, 5 INT, 6 SDA.
- **Sensing point is not at the centre**: datasheet Fig. 6-2 gives X/Y/Z Hall elements at 0.68 mm, 0.73 mm and 1.85 mm from package edges; **[check]** which edges (figure not readable as text).
- VCC 1.7-3.6 V, active current 2.3 mA, I2C 400 kHz and **1 MHz (fast-mode plus, 2.3-3.6 V)**; 10 kSPS for XYZ at 1x averaging, 1.6 kSPS at 8x, 0.4 kSPS at 32x.
- LCSC [web]: A1 `C3716049` (~$0.3-0.6, thousands in stock), A2 `C3715882` (marked "not recommended for new designs" in one snapshot), B1 `C7500517` (stock varies 18-3142), B2 `C41935525`.

### 2.2 Recommendation

| | MLX90393 `-012` (0x10) | TMAG5273A1 (0x35) |
|---|---|---|
| Same driver and calibration pipeline as the 4 pad chips | **yes** | no (different scaling, noise, range) |
| Height on the tab | **1.0 mm** | ~1.45 mm |
| Footprint | QFN 3 x 3 | SOT-23-6 2.9 x 2.8 (hand-solderable) |
| Stock / price | thin at LCSC, ok at Digikey, ~$2-3 | plentiful, ~$0.5 |
| Range | 5-50 mT | up to +-80 mT (A1) |

**Use MLX90393 -012 as the tip chip** (same physics, one driver, one calibration code path, 0.45 mm thinner in the tightest spot). **If -012 cannot be bought, use TMAG5273A1** and accept a second calibration path; the flex layout keeps the tip tab big enough (6 x 6 mm) for either. Do not put both footprints on the first board.

**Optional 6th reference chip:** one more MLX90393 (`-013` if findable, else TMAG5273A1 at 0x35, or an `-012` at 0x11) on the tail near z = 6, on the back side (+Y), **no magnet above it**. It sees only the background (steel, other fingertip's magnets), which can be subtracted. Keep it at least 10 mm from any servo motor [estimate]. It costs a chip and a few mm of tail; **not on the first board** (add after PLAN step 3 shows whether it is needed). Reserve a footprint position on the tail in the layout.

---

## 3. Flex PCB at JLCPCB [web, JLCPCB capability and blog pages, numbers differ between pages, **[check]** on the order page]

- Layers: 1, 2 (up to 4). **Rigid-flex is not offered**; plain flex only.
- Typical **2-layer flex = 0.11 mm total** (PI base 25 um / 12.5 um options, copper, coverlay). Trace/space down to ~3/3 mil (0.076 mm); we use **0.15-0.2 mm**, no need for the limit.
- Stiffeners: **PI** 0.1-0.25 mm, **FR4** 0.1-1.6 mm (0.2 / 0.4 / 0.6 ...), **stainless steel** 0.1 / 0.2 / 0.3 mm. FR4 and PI stiffeners go under component areas so the joints do not crack. **We use FR4 0.2 mm** (rigid enough for QFN, thin).
- **Assembly on flex:** JLCPCB assembles FPC; flex is held in a **carrier fixture** and a **fixture fee** applies. SMT of QFN-16, SOT-23 and 0402 on flex with stiffener is normal practice; the practical limit is the stock of the parts (see 1.4) and the board outline (small boards are put in a panel with a carrier). **[check]** the exact minimum size and fee when ordering a quote: ask for a quote with 12 x 12 + neck + tab outline.
- **Min bend radius, one-time static fold:** JLCPCB pages quote **6x thickness for 1 layer, 10-12x for 2 layers** (0.11 mm -> ~1.3 mm). Dynamic bending: 100x (not our case). **Design rule for the CAD: inner radius >= 2.0 mm** (the r 5 mm arc of the palm-tip corner is fine). Keep stiffener edges >= 1.0 mm away from the start of a bend; traces cross the fold at 90 degrees; no vias, no pads, no 0402 in the bend; round every inside corner (r >= 0.5 mm).
- **Rough cost, 5-10 pieces [estimate, no JLCPCB quote seen]:** bare flex ~$15-40; stiffeners + fixture + stencil + setup ~$40-80; parts $10-17 per board (MLX90393) -> **~$150-300 for 5-10 assembled boards**, dominated by chips. A rigid fallback is much cheaper: 5 pcs 0.6 mm FR4 ~$2-5 + assembly setup ~$8-25 + extended-part fees (each non-basic part ~$3).

### 3.1 Rigid fallback (two boards + wires)

- Pad board: **12 x 12 mm, 0.6 mm FR4** (0.4 mm may exist **[check]**), 4 x MLX + 4 x 100 nF; tip board: **6 x 6 mm, 0.6 mm**, 1 chip + 1 cap. Joined by 4 x 36 AWG wires (~8 mm) soldered to 1.0 mm pads; wire loop strain-relieved with a drop of UV glue. The 4 tail wires leave the pad board.
- Stack: 0.6 + 0.05 solder + 1.0 chip = **1.65 mm** (vs 1.41 mm on flex+stiffener). Slightly taller; costs 0.25 mm of silicone gap.
- Assembly: standard JLCPCB PCBA (no fixture), chips consigned if not in the catalogue.

---

## 4. Numbers for the CAD

**Flex build-up under the pad chips (bottom to top), measured from the pocket floor:**

| Layer | mm |
|---|---|
| FR4 stiffener (back of flex, on the pocket floor) | 0.20 |
| Stiffener adhesive | 0.05 (assumed, **[check]** quote) |
| Flex 2-layer incl. coverlay | 0.11 |
| Solder + paste | 0.05 |
| MLX90393 QFN-16 body | 1.00 |
| **Top of chip above pocket floor** | **1.41 -> use 1.45** |

- Pad chip top = **1.45 mm** above the pocket floor. **Pocket depth 1.5 mm** (0.05 mm air). 0402 caps are 0.5 mm tall: lower than the chips.
- **Sensing point (Hall plates) ~0.4 mm above the board surface** = ~1.0 mm above the pocket floor [estimate]. For the magnet-to-sensor gap in the field table of PLAN.md: gap to the sensing point = gap above the chip top + ~0.6 mm [estimate].
- Tip tab: same stack, **1.41 -> 1.45 mm**. If the tip chip is a TMAG5273: 0.41 + ~1.45 = **~1.86 mm**.
- Flat pad section: **12 x 12 mm** (x -6..+6, z 7..19), chip bodies 3 x 3 at x = +-3, z = 10 and 16 (x 1.5..4.5, z 8.5..11.5 and 14.5..17.5), so 1.5 mm margin to every edge. Chip centres sit on the 6 mm grid. Keep-out around each chip body: 0.5 mm; the middle column x -1.5..+1.5 holds 0402 caps and the routing.
- **Pocket in the core: 12.4 x 12.4 mm** (as in PLAN.md) and 1.5 mm deep, plus a slot for the tail.
- **Tip tab 6 x 6 mm**, centred x = 0, normal tilted 30 deg from +Z toward the palm. On the r 5 mm arc (centre y -2.5, z 20.5) that places the tab centre at about **y -5.0, z 24.8**. **A flat 6 mm tab on an r 5 arc leaves a 1.0 mm gap at the ends (sagitta), so the CAD must cut a flat facet (pocket) at 30 deg** for the tab, 1.5 mm deep, not follow the arc.
- **Neck:** 4 mm wide, no stiffener, ~5-6 mm long path (1.5 mm straight on the pad face from z 19 to 20.5, then around the r 5 arc to the facet). Bends once, inner radius = the core's r 5 mm (>= 2.0 mm rule met). The neck lies on the core surface under the skin: a 4.2 mm wide, 0.15 mm deep groove is recommended so it does not print through.
- **Tail:** 3 mm wide (x -1.5..+1.5) from the pad section (z = 7) down to the solder pads at **z 5.4..6.6** (default, keeps everything at z < 5 untouched). A 0.2 mm FR4 stiffener under the pads. From the pads, 36 AWG wires run through a Ø1.5 mm channel to the DIP axis. The CAD needs a 3.2 x 0.4 mm slot (tail) from the pocket to a small service pocket at z 5..7.5, about 4 x 4 mm. *Option B:* pads at z 3..5 if wires must start closer to the axis (needs a change in the z < 5 zone; ask the owner).
- Fix the board with 2 printed clips or an M1.4 screw as in PLAN.md; **flex-only fixing (no screw hole in the pad section)** keeps the layout simple.

---

## 5. Schematic and netlist (per finger)

```
          3V3 ──┬────────┬────────┬────────┬────────┬────────┐
                │        │        │        │        │        │
              [100nF]  [100nF]  [100nF]  [100nF]  [100nF]  (+ 1uF bulk near tail pads)
                │        │        │        │        │
 U1 (0x0C)  U2 (0x0D)  U3 (0x0E)  U4 (0x0F)  U5 (0x10, tip)
 A1 A0:     GND GND    GND 3V3    3V3 GND    3V3 3V3    GND GND   (U5 is a -012 part)
 all: VDD = VDD_IO = 3V3, VSS = GND, SDA/SCL on shared lines, MS/CS = 3V3 (I2C mode)
 SDA ──────────────── all U SDA
 SCL ──────────────── all U SCL
```

Address strapping (A1 A0 -> address): U1 `GND GND` = 0x0C, U2 `GND VDD` = 0x0D (A0 = 1), U3 `VDD GND` = 0x0E (A1 = 1), U4 `VDD VDD` = 0x0F. Position: U1 (x +3, z 10)... **[CAD/layout team: any mapping is fine, but record it in `params.py`; suggested U1 = (+3, 16), U2 = (-3, 16), U3 = (+3, 10), U4 = (-3, 10), U5 = tip]**.

**MLX90393 QFN-16 pins [datasheet Table 3]:** 1 INT (out), 2 MS/CS (**tie to VDD_IO** for I2C), 3 SCL, 4 N/C, 5 SDA, 6 MISO (**float** in I2C), 7 INT/TRIG, 8 VDD_IO, 9 N/C, 10 N/C, 11 A1, 12 A0, 13 VSS, 14 N/C, 15 VDD, 16 N/C. Datasheet: connect the N/C pins to ground; exposed pad floating or ground (**connect to GND**).

| Item | Choice |
|---|---|
| Decoupling | 100 nF 0402 X7R at VDD, close to pin 15 (and 8 for VDD_IO, tied to 3V3 on the same net, one cap enough). **1 uF 0402** once per board at the tail. Datasheet app circuit: 0.1 uF + 10 k |
| INT / DRDY | **Not wired to the palm.** Chips are polled in burst mode. Test pad for U1 INT only. Do not wire-OR the INT pins: **[check]** output type (push-pull vs open-drain) not confirmed in the datasheet text |
| Pull-ups | **None on the finger.** 2.2 k at the hub (see 6) |
| ESD | The silicone skin insulates the chips, but the wires leave the finger into the hand. Put a low-capacitance ESD array (SDA, SCL, 3V3) at the **hub connector**, not on the tip (space). Optional on the first boards **[estimate]** |
| Test pads | 4 tail pads double as test points (3V3, GND, SDA, SCL); add 1 pad "INT_U1" and one "A-strap" cut-jumper footprint is not needed |
| Via/trace | 0.2 mm traces, 0.3 mm vias (2-layer flex 0.1/0.2 mm min **[check]**), **no vias in the neck and none in the tail bend**; GND pour on the bottom (hatched in the neck), SDA and SCL separated by GND |

### Flex outline (fingertip frame, units mm, top view looking at the pad, +Z up)

```
                         x = -3     0     +3
        z=29.5      ┌─────────────────────┐        <- tip tab, 6 x 6, normal tilted 30 deg
                    │      U5 (0x10)      │           (folds toward the palm on the r5 arc)
        z=23.5      └─────────┬───┬───────┘
                            neck 4 wide  (x -2..+2), path ~5.5 mm, folded
        z=19    ┌────────────┴───┴────────────┐
                │   [U2]   [C]    [U1]        │   x -6..+6   (z 7..19)
        z=16 -> │  (-3,16)  0,16  (+3,16)     │
                │                              │
        z=10 -> │   [U4]   [C]    [U3]        │
                │  (-3,10)  0,10  (+3,10)     │
        z= 7    └──────────┬───┬──────────────┘
                         tail 3 wide (x -1.5..+1.5)
        z= 5.4  [P1][P2][P3][P4]  <- solder pads 0.5 x 1.0 mm, 0.75 pitch, stiffener 0.2 mm under
        z= 0                     (DIP axis, wires go on by channel)
```
(Arc length of the neck is path length, not z; the tab z in the drawing is only schematic: the CAD frame decides the real position on the r5 arc.)

### Tail pads

As built in `hardware/electronics/fingertip_tt5/` (2026-12-06, owner OK): a 2 x 2 grid of 0.55 x 0.90 pads on the 2 mm tail, pitch 0.75 (x) x 1.10 (u); seen from the chip side with the tail pointing down:

| Pad (J1) | Position (x, u) | Signal |
|---|---|---|
| 1 | top left (-0.375, 7.25) | GND |
| 2 | top right (+0.375, 7.25) | SCL |
| 3 | bottom left (-0.375, 6.15) | 3V3 |
| 4 | bottom right (+0.375, 6.15) | SDA |

(The first draft had 4 pads in a row: 3V3, SCL, GND, SDA. The 2 mm tail has no room for that.)

Suggested wire colours: red 3V3, black GND, yellow SCL, green SDA. A 5th reserved pad (INT) is **not** needed; leave the tail at 4 pads.

---

## 6. Wiring through the finger and to the palm

- **4 wires** (3V3, GND, SDA, SCL). A 5th adds stiffness and has no use (INT not needed in polled burst mode).
- **Wire:** 36 AWG silicone-insulated, ~0.4 mm outer diameter each. Twist the pair SDA/GND and SCL/3V3 loosely. Wire resistance ~0.4 ohm/m [estimate]: 0.6 m round trip x 10 mA = 3 mV, negligible.
- **Crossing the DIP:** the wires run **on the DIP axis** through a Ø1.5 mm channel in the printed pin/hollow pin (the DIP pins are Ø3.96, so a hollow pin Ø2 would be needed on one side **[CAD agent: decide]**). On the axis the wires only twist (+-90 deg over several mm), they are not stretched. PIP and MCP crossings use the same approach with service loops as in `docs`/PLAN 4.2; start with wires (the flex stays inside the distal).
- **Do not use the flex tail across joints:** JLCPCB rules of thumb give 100x thickness (11 mm) for dynamic bending, which does not fit the joints.
- **Bus length:** fingertip -> palm hub only ~0.12-0.2 m. Hub (mux or MCU) in the palm; the long run to the forearm is then a 4-wire UART or SPI/I2C-slave link, not the raw sensor bus.
- **Capacitance [estimate]:** 5 chips x ~5 pF + flex traces ~10 pF + 0.2 m wire x ~50 pF/m = 10 pF + mux channel ~20 pF -> **~65-100 pF**. Fast-mode limit 400 pF.
- **Pull-ups:** rise time tr = 0.85 x R x C must stay below 300 ns: R <= 3.5 k at 100 pF. Use **2.2 k to 3V3 on SDA and SCL, one set per finger bus, at the hub** (sink current 1.5 mA < 3 mA spec). With the ESP32-S3 and a TCA9548A, put the pull-ups on the finger side of the mux, and 4.7 k on the upstream side.
- **Max safe SCL:** 400 kHz (chip limit). Do **not** run the S3 at 1 MHz with MLX90393. No buffer needed. A differential buffer (PCA9615 / P82B96) is only needed if a bus runs > 0.5-1 m or > 400 pF; not for this design.
- Noise: servos switch up to ~1-2 A on the hand; keep the sensor 3V3 separate from the servo 6 V, run GND with the signals, and add a 10-22 uF capacitor at the hub per finger.

---

## 7. Hub options for 5 fingers x 5 chips [estimate numbers from section 1.3]

| Option | How | Per-finger rate | Cost / effort |
|---|---|---|---|
| **A. ESP32-S3 + 1 x TCA9548A** | one port, mux channel per finger, 400 kHz | **~128 Hz** all fingers read in turn | ~$1.5 part; uses the servo controller's CPU and bus time |
| **A2. ESP32-S3 two ports** (3 + 2 fingers, one mux each, or port 1 direct for one finger) | | **~210 Hz** | 2 x TCA9548A, still on the servo ESP32 |
| **B. RP2040 palm hub** (5 I2C masters: 2 hardware I2C + PIO state machines) | all fingers in parallel, 400 kHz | **~350-490 Hz** (chip limit, section 1.3) | ~$1 MCU + flash + 3V3 reg; new firmware; output 25 chips x 8 B x 400 Hz ~ 80 kB/s needs UART >= 1.5 Mbaud or USB |
| **C. ESP32-C3** | only one I2C controller -> needs the mux | ~128 Hz | no gain over A |

**Recommendation:** use **A for the bench, the single TT5 finger and the first assembled hand** (no new board; the S3 has a spare port). Design the finger connector (4 wires 3V3/GND/SDA/SCL) so that a palm **RP2040 hub (B)** can replace the mux later without changing any finger. Expect 128 Hz on A: good for force, contact and gross slip, marginal for incipient slip. Build B when the bench shows 200+ Hz is needed. Firmware work (a `tactile_bench` env) belongs to the firmware agent and goes through the safety reviewer.

---

## 8. BOM for 5 boards first batch (+ bench) [web part numbers, verify]

| Qty | Part | Where / number | Note |
|---|---|---|---|
| 20 + 4 spare | MLX90393**SLW**-ABA-011-RE | LCSC C2649492 or Digikey 5031684 | pad chips |
| 5 + 1 spare | MLX90393**ELW**-ABA-012-RE | Digikey 6605148 (LCSC C3716135, stock 0) | tip chips |
| (opt) 5 | TMAG5273A1QDBVR | LCSC C3716049 | fallback tip chip |
| 25 + | 100 nF 0402 X7R | LCSC basic part, e.g. Samsung CL05B104KO5NNNC (C1525, from memory) | per chip |
| 5 + | 1 uF 0402 | e.g. CL05A105KA5NQNC (C52923, from memory) | **[check]** |
| 5-10 | flex PCB 0.11 mm 2-layer + FR4 0.2 mm stiffener | JLCPCB | gerbers + stiffener drawing |
| 1 | TCA9548A (TSSOP-24, `TCA9548APWR`) + 4 x 2.2 k / 4.7 k 0402 | LCSC part number **[check]** | hub A; also as a bench breakout |
| ~2 m | 36 AWG silicone wire (4 colours) | any robotics shop | |
| 4 | N52 magnets: Ø2 x 1 and Ø3 x 1 mm | local magnet shop | alternate polarity (PLAN.md) |
| 2 | MLX90393 breakout (Adafruit 4022 STEMMA QT, or SparkFun) | Adafruit / SparkFun | for bench step 2; check the ordering code and default address (Adafruit ships 0x18 **[web]**) |
| 1 | cheap logic analyser or scope | | verify rise times, address scan |
| spare | hot-air station, solder paste, flux | | hand-soldering fallback |

---

## 9. Next steps and proposed KiCad structure (not created)

```
hardware/electronics/fingertip_tt5/
  tt5_flex.kicad_pro          project (flex, 2 layers, 0.11 mm stackup defined)
  tt5_flex.kicad_sch          one sheet: 5 x MLX90393, caps, strap links, tail connector pads
  tt5_flex.kicad_pcb          outline from the CAD (pad 12x12, neck 4, tab 6x6, tail 3)
  tt5_rigid_fallback/         two small rigid boards (pad 12x12, tip 6x6)
  lib/                        MLX90393 QFN-16, flex pad footprints (or lib tables)
  fab/                        gerbers, stiffener outline, BOM, CPL (pick-and-place), README
  README.md                   addresses, strap table, stack numbers, how to order
```

Steps:
1. Owner confirms: MLX90393 -011 x4 + -012 tip; flex first, rigid fallback; wires not flex across joints.
2. CAD agent takes the numbers of section 4 (pocket 12.4 x 12.4 x 1.5, tip facet at 30 deg, tail slot, neck groove) and returns an outline DXF of the flex.
3. **Get a JLCPCB flex quote with fixture fee and check whether they will assemble with consigned MLX90393** (open question).
4. Buy the chips at Digikey; breakout-board single-taxel bench test (PLAN step 2) can start now with the Adafruit board while the PCB is designed.
5. Draw the schematic and layout in KiCad, run ERC/DRC, design review (neck, stiffeners, no vias in bends), then order 5-10.
6. Log in `research/log.md`; firmware bench env `tactile_bench` (read only, no motors) through the firmware-safety-reviewer.

## Sources

- MLX90393 datasheet rev 012 (18-Nov-2025): https://media.melexis.com/-/media/files/documents/datasheets/MLX90393-datasheet-melexis.pdf
- TMAG5273 datasheet SLYS045C (Apr 2026): https://www.ti.com/lit/pdf/SLYS045
- JLCPCB flex capabilities: https://jlcpcb.com/capabilities/flex-pcb-capabilities ; stiffeners: https://jlcpcb.com/blog/pcb-stiffeners-guide ; design tips: https://jlcpcb.com/blog/852-flex-pcb-design-tips ; flex assembly (fixtures): https://jlcpcb.com/capabilities/pcb-assembly-capabilities
- LCSC: MLX90393SLQ-ABA-011-RE https://www.lcsc.com/product-detail/C1856300.html ; SLW-ABA-011-RE https://lcsc.com/product-detail/3D-Magnetic-Sensors_Melexis-MLX90393SLW-ABA-011-RE_C2649492.html ; ELW-ABA-011-RE C2654971 ; ELW-ABA-012-RE C3716135 ; TMAG5273A1QDBVR https://www.lcsc.com/product-detail/C3716049.html ; TMAG5273B1QDBVR https://www.lcsc.com/product-detail/C7500517.html
- Digikey: MLX90393SLQ-ABA-011-RE https://www.digikey.com/en/products/detail/melexis-technologies-nv/MLX90393SLQ-ABA-011-RE/11506923 ; ELW-ABA-012-RE https://www.digikey.com.br/en/products/detail/melexis-technologies-nv/MLX90393ELW-ABA-012-RE/6605148
