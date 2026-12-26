# Fingertip v3: shopping list

> **Do not order assembled boards yet.** The board is redrawn for a new magnet chip (V3.2, 2026-12-24) and reviewed. Still open: the film test (section 1), a dry fit of the printed parts, and JLC's answer about the coverlay under U5 and U6 (README).
> Prices and stock were read on 2026-12-24 and change quickly. **"Check"** = nobody has confirmed it on a live shop page.

> **Two boards share this list:** V3.2 (15 mm tip) and **V3.5S for the slim 13 mm tip** ([`../fingertip_slim_flex/`](../fingertip_slim_flex/README.md)), the size to build. Same parts; upload V3.5S's own files. Its finger covers also need 7 × M1.6 × 4 self-tapping screws and 4 aluminium tendon pins Ø2 × 12.6 per finger, and the tip's shell takes one brass M1.6 × 6.

For **5 assembled boards** (JLCPCB's minimum) and **2 finished tips**: one to learn on, one to keep, three spare boards.

## 1. Before the board: test the idea (do this first)

The one thing no calculation can settle is how the pressure film behaves. This needs no Tendra board.

| Part | Need | Buy | Price | Where |
|---|---|---|---|---|
| Pressure film, Velostat 0.1 mm (Adafruit 1361) | 10 × 17 mm per tip | 1 sheet, 28 × 28 cm | 60 kr with VAT | **Owner, 2026-12-24: wait for this exact film.** [DigiKey Norway](https://www.digikey.no/en/products/detail/adafruit-industries-llc/1361/7241456): 0 in stock, 1 expected 2 Feb 2027, free delivery above 830 kr. Opencircuit asks €45 shipping to Norway; Kiwi, Berrybase, Pimoroni, The Pi Hut and RobotShop EU were sold out. Backup: [eBay, France](https://www.ebay.com/itm/398184245089), from ~84 kr, but only 0.05 mm thick |
| Multimeter, kitchen weights, two flat bare-metal pads of ~1 × 1.4 mm | 1 | – | – | – |

**Pass:** one cell stays above **3 kΩ** at the hardest press (about 2.5 kΩ is the calculated limit: below it, a fully pressed pad draws more than 15 mA from one chip pin) and changes clearly from 0.1 N up. If it reads 30–150 kΩ at a
normal press (our estimate), the board's 2.2 kΩ resistors (RN1, RN2) should become 10 kΩ (4D02WGJ0103TCE, [C25725](https://www.lcsc.com/product-detail/C25725.html), same size and maker). Better to know before ordering.

## 2. The board (per board; order 5)

JLCPCB solders these. LCSC numbers were checked against the maker's part number and the package.

| Ref | Part | Per board | For 5 | LCSC | Price each |
|---|---|---|---|---|---|
| U1 | Hall chip **TLE493D-W2B6 A0** (`TLE493DW2B6A0HTSA1`, address 0x35) | 1 | 5 | C3715872 (JLC had 895) | ~$1.3–1.7 |
| U2 | Same, **A1** (`…A1HTSA1`, 0x22) | 1 | 5 + spares | C2654990 (**0 at JLC: send in**) | ~$1.66 |
| U3 | Same, **A2** (`…A2HTSA1`, 0x78) | 1 | 5 + spares | C2654994 (**1 at JLC: send in**) | ~$1.66 |
| U4 | Same, **A3** (`…A3HTSA1`, 0x44) | 1 | 5 + spares | C2654992 (**0 at JLC: send in**) | ~$1.66 |
| U5 | Microcontroller STM32G031G8U6 | 1 | 5 | C432211 | $1.05 |
| U6 | Accelerometer LSM6DSOTR | 1 | 5 | C2655100 | $3.88 |
| C1–C4, C6–C8 | 100 nF 0402 X7R | 7 | 35 | C1525 | < $0.01 |
| C5 | 4.7 µF 0402 X5R 10 V | 1 | 5 | C23733 | < $0.01 |
| R1, R2 | 1.5 kΩ 0402 1 % | 2 | 10 | C25867 | < $0.01 |
| RN1, RN2 | 2.2 kΩ × 4 array (see section 1) | 2 | 10 | C26075 (only ~850 left) | < $0.01 |
| R3 | 220 Ω 0402 1 % (in the TX line: limits the current if a finger wire shorts) | 1 | 5 | C25091 | < $0.01 |
| J1 | JST-SH 4-pin SM04B-SRSS-TB | 1 | 5 | C160404 | $0.23 |

- **The four Hall chips are four different parts.** They look alike, and each must sit in its own place: the letter sets its address.
- **U2–U4:** DigiKey had 4,782 / 556 / 1,482. Buy **10 of each** as cut tape and send them to JLC ("consigned parts": 2 % fee, at least
  $10 per shipment, plus a deposit), or let JLC buy them ("global sourcing"; a paid order can't be cancelled). A2 is the scarcest.
- **Never use the old TLI493D-W2BW:** Infineon has discontinued all four versions, and its package doesn't fit.
- **Board cost:** an earlier JLC quote gave **$168.71** for 5 boards, *without* Hall chips, shipping and VAT, and for the old
  layout. Get a new quote. Choose: 2 layers, 0.11 mm flex, 12 µm copper, ENIG gold, **yellow** coverlay, stiffeners as in the README.

## 3. The mechanical parts (2 tips)

| Part | Per tip | Buy | Price | Where / note |
|---|---|---|---|---|
| Magnets **N52** Ø1.5 × 0.5 mm, magnetised through the thickness | 4 | 30 | ~€7 | [supermagnete](https://www.supermagnete.de/eng/disc-magnets-neodymium/disc-magnet-1.5mm-0.5mm_S-1.5-0.5-N) sells **N45** (~7 % weaker field: usable, but calibrate). N52 source: check |
| Silicone sheet **1 mm, 40 Shore A** | 15 pads, under 1 cm² | smallest piece | – | [Persicaner](https://www.persicaner.at/produkt/silikonplatte-1mm-transparent/) sells per m²; no small piece found. Alternative: cast it from [40A silicone](https://makemakeshop.no/nettbutikk/72-silikon/351-formsilikon---haard-40-shore-a-1-kg/) (NOK 459, in stock) |
| **Brass** screw M1.6 × 8, countersunk | 1 | 10 | ~£11 | [ACT Fasteners](https://www.actfasteners.co.uk/products/m1-6-brass-slot-countersunk-screw-din963) was sold out; no other source confirmed |
| **Brass** screw M1.6 × 6 (holds parts during assembly only) | 1 | 5 | – | check |
| Thin braided line, ≤ 0.3 mm (Dyneema/PE) | ~0.3 m | 1 spool | ~NOK 100 | [Biltema 0.12 mm](https://www.biltema.no/fritid/fiske/fiskeliner/flettet-fiskesnore-o-012-mm-x-120-m-2000060607) (material: check) |
| PETG filament | ~35 g for 2 tips, moulds and supports | 100 g | – | from the hand's 1 kg spool |
| M3 × 30 screw + nut + 2 washers (moulds) | – | 4 sets | ~NOK 40 | hardware shop |
| M3 × 16–20 screw (calibration block) | – | 4 | – | hardware shop |

**Never use steel screws or tools near the finished tip.** Steel close by reads as about 0.2 N of false force (simulated).

Pads to cut per tip (mm): 6 × (2.5 × 2.5), 4 × (2.0 × 2.5), 2 × (2.0 × 2.0), 1 × (5 × 2), 1 × (5 × 1.3), 1 × (3 × 2).

## 4. Glue, silicone and consumables

| Part | Used for | Buy | Price | Where |
|---|---|---|---|---|
| Dragon Skin 20, 0.9 kg | Outer skin, ~10 g per cast; plan 3 casts | 1 | €46 | [KauPo](https://www.kaupo.de/shop/en/SILICONE-RUBBER-Platinum-Cure/DRAGON-SKIN-SERIES/Dragon-Skin-20/) (already on the hand's list for TT5) |
| Ease Release 200 | Mould release | 1 | €21 | [FormX](https://www.formx.eu/p/product/ease-release-200-205/ER200/) |
| Sil-Poxy, 14 ml | Gluing the silicone pads | 1 | €16.5 | [FormX](https://www.formx.eu/p/product/sil-poxy-adhesive/SilPoxy/) |
| Double-sided transfer tape, **0.05–0.06 mm** (3M 467MP or 9471) | Board to shell, ~5 cm² per tip | 1 roll | ~€17 | shop: check |
| Thin tape, a strip of 10 × 2 mm | Holds the film's edge | – | – | any |
| Thin two-part epoxy | Hall section, its whole back | 1 small pack | – | any |
| CA glue (thin superglue) | Magnets | 1 | – | any |
| Isopropanol, sandpaper 240–600, mixing cups, 5–10 ml syringes, nitrile gloves | Preparation | – | – | any |

**If you use another silicone glue, it must be neutral-cure.** Glue that smells of vinegar corrodes the board. Latex gloves stop Dragon Skin from hardening.

## 5. Bench test: one tip to the PC

| Part | Need | Price | Where |
|---|---|---|---|
| USB-serial adapter, 3.3 V signals, ≥ 2 Mbaud, even parity (CP2102N Friend) | 1 | €5.69 | [Kiwi](https://www.kiwi-electronics.com/en/adafruit-cp2102n-friend-usb-to-serial-converter-11200) (shipping to Norway from €22.77) |
| JST-SH 4-wire cable, one end cut | 2 | €1–1.5 | [Kiwi](https://www.kiwi-electronics.com/en/jst-cables-pigtails-397) |
| 3.3 V supply with a 100 mA limit | 1 | – | bench supply |

⚠️ **The adapter's power wire is +5 V. Never connect it to the tip:** more than 3.5 V destroys the chips. Power the tip from 3.3 V and
connect only GND, TX and RX to the adapter. Check the wire order against the board's README with a multimeter: cable colours differ.

**Tools:** caliper, 0.1 g scale, tweezers, scalpel, small flat screwdriver, 1.6 mm rod (for the fold), multimeter, known weights.

## 6. Later: wires through the finger and the palm hub

Not needed for the first tip. Buy after the bench test has passed. Design: [`../hand_wiring/README.md`](../hand_wiring/README.md). Finger wires are soldered to the hub (JST-SH contacts
don't take wire this thin).

| Part | Need for 5 fingers | Price | LCSC / where |
|---|---|---|---|
| Bending rig (per rig; make 2–3): micro servo MG90S, MR128ZZ bearing, 2 × M3 × 30 + nuts, 2 × M2 × 8 and 3 × M2 × 6 self-tapping, ~34 g PETG | 1 | – | [`../../cad/wire_tray/`](../../cad/wire_tray/README.md) |
| Hub controller on the bench: Raspberry Pi Pico 2 | 1 | – | any |
| Hub controller in the hand: Waveshare RP2350-Tiny | 1 | $4.5–5.5 | Waveshare |
| Current-limiting switch TPS22945DCKR, one per finger | 5 | – | C47507 |
| ESD protection TPD4E05U06, one per finger | 5 | – | C138714 |
| USB ESD protection USBLC6-2SC6 | 1 | – | C7519 |
| 3.3 V regulator AP7361C-33E | 1 | – | C500795 |
| Series resistor 220 Ω 0402, hub side (the one in the tip is R3, section 2) | 5+ | < $0.01 | C25091 |
| Finger wire for life: Daburn 2420/36 (26 strands, Ø0.33 mm) | ~6 m | €207 per 30 m spool, ex VAT | [DigiKey](https://www.digikey.be/en/products/detail/daburn-electronics/2420-36-YL-100/4844372) (7 in stock). Buy after the rig works |
| Finger wire to try the rig: Adafruit 4733, 36 AWG, 10 m | 1 | €6.89 | [DigiKey](https://www.digikey.fi/en/products/detail/adafruit-industries-llc/4733/13280268) (strand count not published) |
| Better USB-serial: Waveshare USB-TO-TTL-FT232 (optional) | 1 | $7.5–8 | Waveshare |
| USB isolator Olimex USB-ISO-HS (recommended once the servos run) | 1 | €25 | Olimex |

## Rough total

| | |
|---|---|
| Film test (section 1) | ~€10 + shipping |
| 5 boards, assembled (old quote) | ~$170 + shipping + VAT |
| Hall chips, 10 each of A1–A3 + consignment | ~$60 |
| Mechanical parts and consumables | ~€130, of which Dragon Skin €46 |
| Bench adapter and cables | ~€9 + €23 shipping |
| **Two tips, first time** | **about $400–450 with shipping and VAT (estimate)** |

Most of this is one-off: another tip from the spare boards costs only a few euros in magnets, film and silicone.
