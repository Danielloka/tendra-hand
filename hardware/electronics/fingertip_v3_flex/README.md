# Fingertip v3 flex: the whole sensing tip on one flexible board

*2026-12-23, redrawn 2026-12-24 for a new Hall chip. Design rules: 0 errors, 0 unconnected; connections and chip pins also checked by a second script. **Needs a new review before ordering. Not ordered, nothing measured.***

One 2-layer flex, 0.11 mm thick, folded round the fingertip shell (`hardware/cad/fingertip_v3/`, "full tip"):

| Part of the board | What it does |
|---|---|
| **Sheet** (on the pad) | Touch grid: 8 × 11 = 88 bare gold cells, 1.15 × 1.50 mm. A pressure film lies on top |
| **Hall section** (folds 180° into the shell) | 4 × TLE493D-W2B6 (A0–A3) over 4 magnets: 3 forces and 3 torques |
| **Tab** (under the nail cap) | STM32G031G8U6 reads everything; LSM6DSO accelerometer feels vibration (slip) |
| **4 wire pads** (end of the tab) | 3V3, GND, TX, RX for the finger's own wires, see "Two ways to connect" |
| **Tail** | JST-SH: 1 GND, 2 3V3, 3 TX (tip → PC), 4 RX. **Not I2C: never plug it into a Qwiic port** |

| File | What |
|---|---|
| `layout.py`, `tabroute.py` | All geometry, nets and the auto-router → `layout.json`, ~4 min |
| `gen_board.py [--fab]` | KiCad board, rule check, order files in `fab/`, ~20 s. Never edit the board by hand |

Firmware: `firmware/src/fingertip/`. PC: `software/tendra/fingertip.py`, `tip_update.py`. Tests check that pins and geometry agree between board, firmware, CAD and PC.

## Choices worth knowing

- **No pull-down on PA3** (pin 9): ST's older ROM bootloaders hang if that pin is held low, and that loader is how we flash a closed tip. PA3 drives a row instead.
- **SWDIO / SWCLK are rows R4 / R5.** You can reach them on the bare gold rings until the film goes on, or in the first 100 ms after power-up.
- **Openings are drawn the way JLC makes them** on flex: 0.1 mm wider than the pads, and webs under 0.5 mm fall out. JLC asks for 0.15 mm from an opening to foreign copper. **That does not fit everywhere under U5, RN1, RN2 and U6:** 7 vias (closest 0.075 mm, C1 under U5) and about 100 short pieces of track (closest 0.056 mm, at RN2) are nearer. Beside the hand-soldered wire pads every via keeps 0.15. Foreign copper is never bare inside an opening as drawn. The ground pour stays out of them.
- **Copper keeps 0.3 mm from the edge** (the rule check enforces it).
- **R3, 220 Ω in the TX line**, protects U5 and the palm hub if a wire shorts or one side is off. It sits before the wire pads, so it also protects a cut board.
- **RN1 / RN2 are 2.2 kΩ** until the film is tested. If a cell reads 33–150 kΩ at a normal press (our estimate), 10–15 kΩ is better.
- **No solder paste on the grid** (the script stops if there is any): solder there would ruin it.
- **Row pins: 15 mA absolute maximum.** Worst case is all 88 cells pressed equally: the driven row then feeds 8 cells, each in series with 2.2 kΩ ∥ (cell / 10). On top of that comes what leaks through the film straight to the grounded rows beside it (missed until the review of 2026-12-26). With both, 15 mA is reached at about 2.5 kΩ per cell: **the lowest allowed cell resistance is 3 kΩ** at the hardest press. Measure the film first, and don't stream with metal lying on the bare grid.

## Two ways to connect

- **Bench:** the tail with J1.
- **Tail connector J1**, pin 1 to 4: **GND, 3V3, TX, RX**. **Wire pads**, left to right: **3V3, GND, TX, RX**. The first two are swapped!
- **In a finger:** cut the tail along the dashed line on the board (7.2 mm from the joint axis, below the pads) and solder 4 × 36 AWG wires to the pads (0.6 × 1.0 mm, 1.0 mm apart, 7.5–8.5 mm from the joint axis, stiffener behind). A **+** is printed beside the 3V3 pad; the other names are printed on the tail, so solder or mark the wires before you throw it away. The cut tracks end in the cut edge: 3V3 and GND are 0.70 mm apart there. Look at the edge with a magnifier, measure 3V3 to GND, then seal it with a dab of neutral-cure silicone.
- Solder the wires **before** the tab is taped to the shell (heat).

## Ordering (JLCPCB, Standard PCBA; ask for a quote first)

1. 2-layer flex, 0.11 mm, 12 µm copper, ENIG (2 µ" gold for the grid if it is affordable), **yellow** coverlay (white is thicker, which hurts the film's contact), top-side assembly. Let JLC make the panel (rails, fiducials, tabs).
2. **FR4 stiffeners on the back**, sizes on the `Dwgs.User` layer: 0.4 mm behind the Hall section, 0.2 mm behind the tab and the wire pads, 0.4 mm behind the connector. **Never stainless steel** (magnetic).
3. Remark to copy: *"No solder paste and no solder on the 8 × 11 touch grid. Gang openings at U1–U6, RN1, RN2 are OK. The coverlay islands under U5 (2.9 × 2.9 mm) and U6 (1.6 × 1.1 mm) must stay: please confirm you can make them, or tell us before production. Please confirm part placement and polarity before production."*
4. **Hall chips:** A0, A1, A2, A3: one of each per tip, not interchangeable. JLC had stock of A0 only, so send in A1–A3. All parts, shops and prices: [`BOM.md`](BOM.md).
5. **Check the placement preview before paying**, with "Confirm Parts Placement" on. Board seen from the top, touch grid to the left, connector at the bottom. Pin 1 (pink dot) must be here:

   | Part | Pin 1 |
   |---|---|
   | U1, U3 (right column of Hall chips) | bottom left |
   | U2, U4 (left column) | top right |
   | U5 | top edge, right end |
   | U6 | top left |
   | RN1, RN2 | the two pad rows lie **horizontally**, dot top left or bottom right |
   | J1 | left contact |

   JLC draws some parts turned against KiCad, even the four Hall chips differ from each other. `gen_board.py` therefore turns JLC's own drawing
   (`jlc_pads.json`, from the EasyEDA library, 2026-12-24) until it fits our pads, and stops if it doesn't. Before that, U1, U3, U4, RN1 and RN2
   were 90° wrong in `cpl.csv`. **The preview still has the last word.** If a part number changes, add its pads to that file.
6. Ask them in writing about: 0.35 / 0.15 mm vias, 0.1 mm tracks, the openings closer than 0.15 mm (above), and small gaps between parts: Hall chip to its capacitor 0.16 mm (0.085 with the biggest parts allowed), RN1 to RN2 0.20 (0.10), Hall chip to Hall chip 0.26 (0.16). `gen_board.py` stops if these shrink.

**Quote seen 2026-12-23 (old layout, 5 boards, not ordered; get a new one):** boards with FR4 stiffeners $46.80 + assembly $121.91 = **$168.71**, without the Hall chips, shipping and VAT. Bare boards with stiffeners: $42.19 + shipping. Settings: Gold Fingers No, FR4 0.2 + 0.4 mm, panel by JLCPCB 1 × 1.

**Cheaper first step:** 5 bare flexes without parts (fold test, arm length, film on the grid with a multimeter). Put the coverlay question in that order too.

**When boards arrive:** measure for shorts between C0–C1, C1–C2, C6–C7, R1–R2, RX–R4 and 3V3–GND: the tightest spots, if the coverlay lies 0.1 mm off.

## First power-on

1. Before folding: 3V3 to GND not shorted. Then 3.3 V **limited to 100 mA** (expected about 40 mA; the Hall chips' maximum is 3.5 V).
2. Flash over the tail with a **3.3 V** USB-serial adapter that can do 2 Mbaud (e.g. FT232H, CP2102N): `uv run python -m tendra.tip_update --port COMx firmware/.pio/build/fingertip_v3/tip.bin` (**not** `firmware.bin`)
3. `uv run python -m tendra.fingertip --port COMx --seconds 5`: `found=1F` means all 4 Hall chips and the accelerometer answer; `touch=1` means the grid reader is up.
4. Bend the U round a 1.6 mm rod to about 90°, **once**, and repeat step 3. The rest of the fold happens during assembly (`hardware/cad/fingertip_v3/FULL_TIP.md`). The film goes on after that.
