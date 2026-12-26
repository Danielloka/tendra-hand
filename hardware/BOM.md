# Tendra Hand V1: shopping list

> **One right hand with its wrist and forearm**: the CadQuery palm, wrist and forearm, the Fusion fingers ("Palm v2")
> and 18 × Feetech **HLS3606M**. Updated 2026-12-14. Pictures are the shops' own photos and link to nothing; click
> the **part name** to open the shop. Prices are rough snapshots (USD) from 2026-12-14: check them in the cart.
> The firmware and the simulation still describe the older SCS0009 V1.

**How to read it:** sections 1–11 say what each part is for and how many go where. The **[order list](#order-list-totals)**
at the end adds every use of a part into one total, with how much to buy. Section 12 (touch fingertips) is a later
step with its own subtotal.

## At a glance

| | Different parts to buy | Rough cost |
|---|---|---|
| 1. Motors and control | 2 (+2 owned) | ~$350 ($10 if the servos are sponsored) |
| 2. Bearings | **4** | ~$35 |
| 3. Tendons and tubes | 4 | ~$75 |
| 4. Pins and rods | **2** | ~$8 |
| 5. Wrist drive | 4 | ~$20 |
| 6. Screws, set screws, inserts | 7 (only **M2** and **M3**, plus 2 exceptions) | ~$40 |
| 7. Glue | 2 | ~$32 |
| 8. Power | 7 | ~$75 |
| 9. Cooling | 2 | ~$19 |
| 10. Filament | 2 (+1 optional) | ~$51 (+$37) |
| 11. Tools | 4 | ~$47 |
| **Total for the hand** | **~40** | **~$750**, or **~$410 with sponsored servos** |
| 12. Touch fingertips (later) | 13 | ~$300–370 |

Parts were merged to keep the list short (owner, 2026-12-14): **one joint bearing** (MR84ZZ) for every finger, thumb
and wrist joint; **one idler bearing** (MR63ZZ) wherever a strand turns (forearm and thumb); **screws only M2 and M3**
(every screw in the forearm bay is the same M2 × 8). Some of these need small CAD changes:
see [Design changes](#design-changes-these-merges-need).

---

## 1. Motors and control

| Picture | Part | Used where | Total | Buy | ~Price |
|---|---|---|---|---|---|
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/Scf20ae8a2fd84b428f8948b50ead6a301.jpg" width="70" alt="Feetech HLS3606M servo"> | [**Feetech HLS3606M** servo](https://www.feetechrc.com/720955) (Feetech, single shaft HL-3606-C001; also on [AliExpress](https://www.aliexpress.com/item/1005007103453444.html)). Sponsored by Feetech, our servo partner | 16 hand joints (IDs 1–16) + 2 wrist (17, 18) | **18** | 20 (2 spare) | ~$340 (≈$17 each) |
| — | [Feetech 3-pin bus cable](https://www.aliexpress.com/w/wholesale-feetech-servo-bus-cable.html) (search: "Feetech 3P 5264 bus cable") | Links between the splitters (2 lines × 6) + URT-2 → first splitter of each line (2) | 14 | 15 | ~$15 |
| — | **SCS-Y4-2012** bus splitter (3 ports: in, servo, out; C+/C− pads for power) | Beside the forearm for now (the cables leave through the side covers): 2 lines of 8 servos, 7 per line | 14 | 15 | ~$15 |
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/Sac26b6bc56a94b368db67531b4bd610eT.png" width="70" alt="ESP32-S3 dev board"> | [ESP32-S3-N16R8 dev board](https://www.aliexpress.com/item/1005013033169318.html) (pick the N16R8 option) | Controller | 1 | **owned** | ($6) |
| — | Feetech FE-URT-2 (FE-URT2-C001; [FE-URT-1](https://www.seeedstudio.com/Feetech-FE-URT-1-p-6705.html) before) | ESP32 ↔ servo bus, signal + GND only (outside the forearm for now) | 1 | **owned** | ($10) |

Measure one servo before printing the spine and frames: horn seat height, tab hole spacing and the shaft thread
come from the drawing, not from a real part.

## 2. Bearings (4 types)

| Picture | Part | Used where | Total | Buy | ~Price |
|---|---|---|---|---|---|
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/H4423ba19e0f649deb8e69b5d1bbe189e1.jpg" width="70" alt="MR84ZZ bearing"> | [**MR84ZZ** 4 × 8 × 3 mm](https://es.aliexpress.com/item/32335253074.html) (pick ZZ 4x8x3, not 4x8x2) | Fingers 4 × 4 joints × 2 = **32** · thumb `cmc_flex`, `mcp_flex`, `ip` 3 × 2 = **6** · wrist cardan **4** | **42** | 50 (5 packs of 10) | ~$14 |
| — | [**MR63ZZ** 3 × 6 × 2.5 mm](https://www.ebay.de/itm/303749604968) (10-pack; or AliExpress: search "MR63ZZ 10pcs") | Forearm turning idlers, one per strand **32** · thumb `cmc_rot` idlers in the palm **2** · spares for lost or rough ones **16** | **34** | 50 (5 packs of 10) | ~$12 |
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/S1efc10f6bea243a9bac5d54e48f35f6b8.jpg" width="70" alt="MR128ZZ bearing"> | [**MR128ZZ** 8 × 12 × 3.5 mm](https://www.aliexpress.com/item/1005006494444569.html) | Spool tip bearings in the side covers **16** · wrist module bearing plates **2** | **18** | 20 (2 packs) | ~$8 |
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/S58f7fc4ee63d4b42a7aff9efbd7c0e7dJ.jpg" width="70" alt="6700ZZ bearing"> | [**6700ZZ** 10 × 15 × 4 mm](https://aliexpress.com/item/1907469475.html) | Thumb rotation (`cmc_rot`) base in the palm | **2** | 1 pack of 10 | ~$3 |

The finger and thumb **axles are printed** into the finger modules (Ø 3.96 mm in the Fusion parts), so they cost nothing.

## 3. Tendons and tubes

| Picture | Part | Used where | Total | Buy | ~Price |
|---|---|---|---|---|---|
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/S44b0c4c5c16b4a2580ac382ad79675976.jpg" width="70" alt="braided PE line"> | [**Dyneema / PE braid 0.40 mm**](https://www.aliexpress.com/i/3256805856035587.html) (8-strand, ~60 lb; check the diameter option) | 32 strands × ~0.5 m (16 joints × flexor + extensor) | ~16 m | 100 m spool | ~$12 |
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/HTB1cDWfe8Gw3KVjSZFwq6zQ2FXav.jpg" width="70" alt="PTFE tube"> | [**PTFE tube 1 mm ID × 2 mm OD**](https://www.aliexpress.com/item/32730855848.html) | 32 sheaths, forearm → wrist → palm | ~12 m | 20 m | ~$40–60 (cheaper as one bulk length) |

Not 0.15 mm line: it can snap at HLS stall (research log 2026-12-10).

## 4. Pins and rods (2 types)

| Picture | Part | Used where | Total | Buy | ~Price |
|---|---|---|---|---|---|
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/S5bd31755c11640cfb79654225a9e6c21R.jpg" width="70" alt="aluminium round rod"> | [**2 mm aluminium rod**](https://www.aliexpress.com/item/1005009599022636.html) (2 × 500 mm option) | Wrist U-joint pins 2 × 9 mm · wrist stop pins 4 × 6 mm · finger edge rods (if used) | ~0.1 m + finger rods | 1 m | ~$3 |
| — | [**3 mm steel dowel pins**](https://www.aliexpress.com/w/wholesale-3mm-dowel-pin-304-stainless.html) (search link; 304 stainless, 3 × 6 and 3 × 10) | Forearm idler axles 32 × (3 × 6) · thumb idler axles 2 × (3 × 10) | 34 | 50 + 5 | ~$5 |

Cut the 2 mm rod with a fine saw or side cutters and deburr. The dowel pins are bought to length (no cutting).

## 5. Wrist drive

| Picture | Part | Used where | Total | Buy | ~Price |
|---|---|---|---|---|---|
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/S84250ba5c99b4cec8ffa48eb81adbbfd5.png" width="70" alt="T8 lead screw"> | [**T8 lead screw, lead 8**, 100 mm](https://www.aliexpress.com/item/1005007457419235.html) (choose **lead 8** (4-start), not lead 2) | One per wrist module, cut to 82 mm | 2 | 2 | ~$12 |
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/Hf9808583dc124b74a9c4b02006138c3eM.jpg" width="70" alt="T8 brass nut"> | [T8 × 8 brass flange nut](https://www.aliexpress.com/item/4000777123199.html) | Carriages | 2 | 2 | ~$1 |
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/S229f667d63614cc79a2a44df12038dcdq.jpg" width="70" alt="M3 ball link"> | [M3 RC ball link](https://www.aliexpress.com/item/1005004043955065.html) (check: 4.8 mm ball) | Carriage → push rod | 2 | 2 | ~$4 |
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/Sa7cbc573d0b14c2f92d7d58afed41f52r.jpg" width="70" alt="M3 threaded rod"> | [M3 stainless threaded rod](https://aliexpress.com/item/1005009252035403.html) (100 mm) | Push rods, 2 × ~44 mm | 1 | 1 | ~$2 |

## 6. Screws, set screws and inserts

Only **M2** and **M3**, with one exception that the parts force on us (marked ⚠).

| Picture | Part | Used where | Total | Buy | ~Price |
|---|---|---|---|---|---|
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/S82468c59a5154e338bb3807929aedd07H.jpg" width="70" alt="M2 self-tapping screws"> | [**M2 × 8 self-tapping**](https://www.aliexpress.com/w/wholesale-M2x8-self-tapping-screw-pan-head.html) (search link; pan head, self-tapping) | Forearm: servo tabs 16 × 4 = **64**, tab beams **6**, plates **14**, side covers **12**, lane hatches **12**, transition shell **8** · wrist servo tabs **8** · palm cover **4** · wrist modules **8** (or the test side plugs, same holes) · spool lock screws **16** (one per spool, through the hat into the hub post) | **152** | 200 | ~$5 |
| — | [**M2 × 6**](https://www.aliexpress.com/w/wholesale-M2x6-set-screw-cup-point.html) and [**M2 × 5 set screw**](https://www.aliexpress.com/w/wholesale-M2x5-set-screw-cup-point.html) (search links; DIN 916, cup point) | M2 × 6: spool drive pins 16 × 4 = **64** (longer since 2026-12-26) · M2 × 5: wrist coupler pins **8** | **72** | 100 | ~$14 |
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/Seea1ef983d724c4dafa0fbdaadef472av.jpg" width="70" alt="M3 socket screw kit"> | [**M3 socket head kit**](https://www.aliexpress.com/w/wholesale-M3-socket-head-cap-screw-assortment-kit.html) (search link; a kit with 8, 10, 12 and 16 mm) | **× 8:** palm → wrist 4, module back columns 4, nut flanges 4 = 12 · **× 10:** dev lugs 4 + transition → wrist 4 = 8 · **× 12:** U-joints 2 · **× 16:** fan 4 | **26** | 1 kit | ~$10 |
| — | **Set screws** [M3 × 4](https://www.aliexpress.com/w/wholesale-M3x4-set-screw.html) + [M4 × 8](https://www.aliexpress.com/w/wholesale-M4x8-set-screw.html) (search links) | M3 × 4: wrist couplers and collars **6** · ⚠ M4 × 8: the 4 mm **axles** of the wrist cardan's MR84ZZ bearings **4** | 6 + 4 | 10 + 10 | ~$5 |
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/Sd70dc273097b40b3a445ffeccffb1901K.jpg" width="70" alt="brass heat-set inserts"> | **Heat-set inserts** [M3 × 5.7](https://www.aliexpress.com/w/wholesale-M3x5.7-heat-set-insert.html) (hole Ø 4.0) + [M4 × 4](https://www.aliexpress.com/w/wholesale-M4x4-heat-set-insert.html) (OD 5.6) (search links) | M3: wrist flange, lugs, forearm top, carriages, ball studs ~**20** · M4: under the 4 axle set screws **4** | 20 + 4 | 50 + 10 | ~$7 |

⚠ **Why the exception:** the **M4 × 8 set screws** are not fasteners but the steel 4 mm axles of the wrist cardan's MR84ZZ bearings.
The servo's horn keeps **Feetech's own screw** (comes with the servo); nothing else goes into the servo shaft.

## 7. Glue

| Picture | Part | Used where | Buy | ~Price |
|---|---|---|---|---|
| <img src="https://images.clasohlson.com/medias/sys_master/h6a/hff/68939738906654.jpg" width="70" alt="Loctite threadlocker"> | [Medium threadlocker](https://www.clasohlson.com/no/Loctite-skruelasing-/p/31-9015) (Clas Ohlson; Loctite 243 class) | Every set screw | 1 | ~$12 (130 NOK) |
| <img src="https://m.media-amazon.com/images/P/B0B8L9TW56.01._SCLZZZZZZZ_.jpg" width="70" alt="Loctite 638"> | [Bearing retainer Loctite 638](https://www.amazon.de/dp/B0B8L9TW56) (Amazon.de) | Bearings pressed into printed parts | 1 | ~$20 |

## 8. Power and wiring

18 servos stalling at once draw up to ~23 A, so the supply must be big. The HLS3606M runs on 4.5–7.4 V.

| Picture | Part | Used where | Total | Buy | ~Price |
|---|---|---|---|---|---|
| — | [**Mean Well RSP-150-5**](https://www.mouser.com/ProductDetail/MEAN-WELL/RSP-150-5?qs=hJ2CX3hEdVE7RaMUbpovPg%3D%3D) (5 V / 30 A, trim up to ~5.5 V; also at [RS Norway](https://no.rs-online.com/web/p/switching-power-supplies/7911061)) | Servo power | 1 | 1 | ~$50 |
| — | [Emergency stop, 22 mm, latching 1NC](https://www.aliexpress.com/w/wholesale-red-mushroom-emergency-stop-push-button.html) (search: "XB2-ES542") | Cuts servo power at once | 1 | 1 | ~$2 |
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/S9c550a79ec21473480ae3311ca995c12P.jpg" width="70" alt="blade fuse holder"> | [Blade fuse holders + fuses](https://www.aliexpress.com/item/1005012706853763.html) (pick **5 A** for the hand lines, 10 A for the wrist) | One per branch: the 2 hand bus lines (8 servos each, fed at their middle splitter) + the wrist servos | 3 | 5 | ~$4 |
| — | [1000 µF 16 V capacitors](https://www.aliexpress.com/item/1005006048291139.html) (10 pcs) | One per branch | 3 | 10 | ~$2 |
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/Saae68ed3b6a040de9635baa08ef84af6a.jpg" width="70" alt="bus bar"> | [4-stud bus bar](https://www.aliexpress.com/item/1005012609315770.html) (+ ring terminals) | Splits + and − into 3 branches (not through the FE-URT-1) | 2 | 2 | ~$5 |
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/S9efe7d97344e459ebd9bcc01436f7225V.jpg" width="70" alt="silicone wire"> | [Silicone wire kit incl. 16 AWG](https://www.aliexpress.com/item/1005005450546335.html) | Supply → branches → servos | ~2 m | 1 kit | ~$8 |
| <img src="https://ae-pic-a1.aliexpress-media.com/kf/S911e96df18094ca6944828f554c9d7ceJ.png" width="70" alt="XT60 connectors"> | [XT60 pairs with leads](https://www.aliexpress.com/item/1005006069296787.html) | Plug the hand off the supply | 2 | 3 | ~$3 |

At 5.5 V the servos give ~0.53 N·m instead of 0.59 at 6 V. A real 6 V / 25 A supply was not found in a good shop;
it is an upgrade for later.

## 9. Cooling

| Picture | Part | Used where | Buy | ~Price |
|---|---|---|---|---|
| <img src="https://m.media-amazon.com/images/P/B00NEMGCIA.01._SCLZZZZZZZ_.jpg" width="70" alt="Noctua NF-A4x10 5V fan"> | [Noctua NF-A4x10 5V](https://www.amazon.de/dp/B00NEMGCIA) | Under the forearm's bottom plate (4 × M3 × 16 from the kit) | 1 | ~$17 |
| — | [IRLZ44N MOSFET switch module](https://www.aliexpress.com/w/wholesale-IRLZ44N-mosfet-module.html) (search link) | ESP32 switches the fan when a servo gets warm | 1 | ~$2 |

## 10. Filament

| Picture | Part | Used where | Buy | ~Price |
|---|---|---|---|---|
| <img src="https://3d.nice-cdn.com/upload/image/product/large/default/3djake-petg-black-237467-en.jpg" width="70" alt="PETG filament"> | [**PETG** 1.75 mm, 1 kg](https://3djake.com/3djake/petg-black-2) (3DJake) | Palm, fingers, forearm bay, spools, covers, wrist | 1 kg | ~$22 |
| <img src="https://3d.nice-cdn.com/upload/image/product/large/default/3djake-tpu-a95-black-1207069-en.png" width="70" alt="TPU filament"> | [TPU 95A 1.75 mm](https://www.3djake.com/3djake/tpu-a95-black) | Palm and finger pads | 1 roll | ~$29 |
| <img src="https://3d.nice-cdn.com/upload/image/product/large/default/polymaker-fiberon-pa612-cf15-black-175-mm-500-g-1799916-en.png" width="70" alt="PA-CF filament"> | *Optional:* [PA612-CF15, 500 g](https://www.3djake.com/polymaker/fiberon-pa612-cf15-black) | Stronger wrist parts (PETG also works) | 0.5 kg | ~$37 |

Print the bearing fit ring and the spool test set before the full run.

## 11. Tools (only what's missing)

| Picture | Part | For | ~Price |
|---|---|---|---|
| <img src="https://m.media-amazon.com/images/P/B000V4B2ZW.01._SCLZZZZZZZ_.jpg" width="70" alt="Bondhus ball-end hex key"> | [2.5 mm ball-end hex key](https://www.amazon.de/dp/B000V4B2ZW) (Bondhus) | Palm screws through the open back | ~$15 |
| — | [Pin punch set 2–6 mm](https://www.amazon.de/dp/B003YC996M) | Pressing in the 2 mm pins and the 3 mm idler dowels | ~$16 |
| — | [Heat-set insert tips M2–M5](https://www.amazon.de/dp/B08B17VQLD) | Inserts with a soldering iron | ~$11 |
| — | Tension key (printed, `cad/forearm/out/parts/tension_key`) + a thin PH0/PH1 screwdriver (straight shaft ≤ 4 mm, ≥ 35 mm long) | Spool tensioner; replaces the 12 mm socket (2026-12-22) | $0 |

Also useful: digital calipers, a luggage scale or hanging weights (tendon tests), a sharp tube cutter.

## 12. Touch-sensing fingertips (later step)

> **Don't buy from this table.** It is the older TT5 tip. The current tip is **v3**, with its own list:
> [`electronics/fingertip_v3_flex/BOM.md`](electronics/fingertip_v3_flex/BOM.md) (2026-12-24; not ready to order).

Details: `electronics/fingertip_tt5/README.md`. Not needed to make the hand move.

| Picture | Part | Used where | Total | Buy | ~Price |
|---|---|---|---|---|---|
| <img src="https://mm.digikey.com/Volume0/opasdata/d220001/derivates/1/003/213/191/413%7E16QFN-1-3X3%7ELW%7E16_sml%28200x200%29.jpg" width="70" alt="MLX90393 QFN"> | [MLX90393**SLW-ABA-011**-RE](https://www.digikey.com/en/products/detail/melexis-technologies-nv/MLX90393SLW-ABA-011-RE/5031683) (Digi-Key) | Pad chips, 4 per tip | 20 | 24 | ~$43 |
| <img src="https://mm.digikey.com/Volume0/opasdata/d220001/derivates/1/003/213/191/413%7E16QFN-1-3X3%7ELW%7E16_sml%28200x200%29.jpg" width="70" alt="MLX90393 QFN"> | [MLX90393**ELW-ABA-012**-RE](https://www.digikey.com/en/products/detail/melexis-technologies-nv/MLX90393ELW-ABA-012-RE/6605148) (Digi-Key; send to JLC) | Tip chip, 1 per tip | 5 | 6 | ~$12 |
| — | [TT5 flex PCB, assembled](https://jlcpcb.com/pcb-fabrication/flexible-pcb) (JLCPCB; files in `electronics/fingertip_tt5/fab/`) | One per tip | 5 | 5–10 | ~$80–150 |
| — | [N52 magnets Ø 2 × 1 mm](https://www.aliexpress.com/w/wholesale-neodymium-magnet-2x1mm.html) (check "N52") | 5 per tip | 25 | 50 | ~$5 |
| <img src="https://www.formx.eu/p/image.php/large/29ee90afb2cbfe4c.jpg" width="70" alt="Dragon Skin 20"> | [Dragon Skin 20, trial unit](https://shop.smooth-on.com/dragon-skin-20) | Skin shell (1 mm, holds the magnets) | 1 | 1 | ~$39 |
| <img src="https://www.formx.eu/p/image.php/large/290d2ebb28101a89.jpg" width="70" alt="Dragon Skin 10"> | [Dragon Skin 10 Medium, trial unit](https://shop.smooth-on.com/dragon-skin-10-medium) | Soft layer | 1 | 1 | ~$39 |
| <img src="https://www.formx.eu/p/image.php/large/9123aeae3d7752f9.jpg" width="70" alt="Ease Release 200"> | [Ease Release 200](https://www.formx.eu/seal-and-release/release-agents/ease-release/ease-release-200---340-gr.php) (FormX; aerosol) | Mould release | 1 | 1 | ~$23 |
| — | [Brass M1.6 screws](https://www.aliexpress.com/w/wholesale-M1.6-brass-screw.html) (search link) | Board screw (never steel near the chips) | 5 | 1 pack | ~$3 |
| — | [Brass tube 4 mm OD](https://www.aliexpress.com/item/4000337533587.html) (thin wall) | **Don't buy** (2026-12-24): the hollow DIP pin was dropped, the wires go in side trays | 0 | – | – |
| — | [36 AWG silicone wire](https://www.aliexpress.com/w/wholesale-36awg-silicone-wire.html) (search link) | 4 wires per tip | ~2 m | 4 colours | ~$5 |
| <img src="https://cdn-shop.adafruit.com/970x728/2717-05.jpg" width="70" alt="TCA9548A breakout"> | [Adafruit TCA9548A](https://www.adafruit.com/product/2717) | I2C hub for the first hand | 1 | 1 | ~$7 |
| <img src="https://cdn-shop.adafruit.com/970x728/4022-10.jpg" width="70" alt="Adafruit MLX90393 breakout"> | [Adafruit MLX90393 breakout](https://www.adafruit.com/product/4022) | Bench test before ordering PCBs | 2 | 2 | ~$30 |
| — | M2 screws (from section 6's M2 × 8 bag, or short M2 machine screws) | Nail clamps, 2 per tip | 10 | — | — |

---

## Order list (totals)

Every use of a part added up. **Need** = what the hand uses; **Buy** = with packs and spares.

| ✓ | Part | Need | Buy | ~Price |
|---|---|---|---|---|
| ☐ | Feetech HLS3606M | 18 | 20 | $340 |
| ☐ | Feetech bus cables | 14 | 15 | $15 |
| ☐ | SCS-Y4-2012 bus splitters | 14 | 15 | $15 |
| ☐ | **MR84ZZ** 4 × 8 × 3 | **42** | 50 | $14 |
| ☐ | **MR63ZZ** 3 × 6 × 2.5 | **34** | 50 | $12 |
| ☐ | **MR128ZZ** 8 × 12 × 3.5 | **18** | 20 | $8 |
| ☐ | **6700ZZ** 10 × 15 × 4 | **2** | 10 | $3 |
| ☐ | Dyneema/PE braid 0.40 mm | 16 m | 100 m | $12 |
| ☐ | PTFE 1 × 2 mm | 12 m | 20 m | $50 |
| ☐ | 2 mm aluminium rod | ~0.1 m | 1 m | $3 |
| ☐ | 3 mm steel dowel pins (3 × 6, 3 × 10) | 32 + 2 | 50 + 5 | $5 |
| ☐ | T8 lead-8 screw, 100 mm | 2 | 2 | $12 |
| ☐ | T8 × 8 brass nut | 2 | 2 | $1 |
| ☐ | M3 ball link | 2 | 2 | $4 |
| ☐ | M3 threaded rod | 0.1 m | 1 | $2 |
| ☐ | M2 × 8 self-tapping | **152** | 200 | $7 |
| ☐ | M2 set screw: 64 × M2 × 6 + 8 × M2 × 5 | **72** | 100 | $14 |
| ☐ | M3 socket head (8/10/12/16 mm) | **26** | 1 kit | $10 |
| ☐ | M3 × 4 set screw | 6 | 10 | } $5 |
| ☐ | M4 × 8 set screw (axles) | 4 | 10 | } |
| ☐ | M3 heat-set insert | ~20 | 50 | } $7 |
| ☐ | M4 heat-set insert | 4 | 10 | } |
| ☐ | Threadlocker (medium) | 1 | 1 | $12 |
| ☐ | Loctite 638 | 1 | 1 | $20 |
| ☐ | Mean Well RSP-150-5 | 1 | 1 | $50 |
| ☐ | Emergency stop | 1 | 1 | $2 |
| ☐ | Fuse holders (5 A × 2, 10 A × 1) | 3 | 5 | $4 |
| ☐ | 1000 µF 16 V capacitors | 3 | 10 | $2 |
| ☐ | Bus bars | 2 | 2 | $5 |
| ☐ | 16 AWG silicone wire | 2 m | 1 kit | $8 |
| ☐ | XT60 pairs | 2 | 3 | $3 |
| ☐ | Noctua NF-A4x10 5V | 1 | 1 | $17 |
| ☐ | MOSFET module | 1 | 1 | $2 |
| ☐ | PETG 1 kg | 1 | 1 | $22 |
| ☐ | TPU 95A | 1 | 1 | $29 |
| ☐ | Tools (key, punch set, insert tips, socket) | – | as needed | $47 |
| | **Total for the hand** | | | **≈ $750** (≈ $410 with sponsored servos) |
| | + optional PA-CF | | | + $37 |
| | + touch fingertips (section 12) | | | + $300–370 |

**Bearings: 4 types, 96 bearings in the hand** (42 MR84ZZ + 34 MR63ZZ + 18 MR128ZZ + 2 6700ZZ).
**Screws: 126 M2 tapping + 72 M2 set + 26 M3 + 10 set screws (M3/M4)** ≈ 234 in total (plus Feetech's own horn screws).

---

## Design changes these merges need

The merges are decided (owner, 2026-12-14); the CAD does not show all of them yet:

Done (2026-12-14, `cad/forearm/`):

- ✅ **No M2.3 × 20 centre screw** (owner): the horn keeps Feetech's own screw; an M2 × 8 self-tapping through the hat into the hub post locks the tensioner.
- ✅ **No 18G steel thumb guides** (owner): the thumb's strands run in PTFE all the way in the Fusion design (the bent steel guides were the CadQuery palm study's).
- ✅ **No PTFE 2 × 4 mm neck eyelet** (owner): it was a Ø4 × 1.2 ring in the CadQuery palm study's thumb base, not in the Fusion design.
- ✅ **Forearm turning rods → MR63ZZ idlers** on 3 × 6 mm dowels (owner): ~2 % friction instead of ~27 %; the bay
  is 4 mm taller (forearm 247 → 251 mm). The thumb's two `cmc_rot` idlers stay MR63ZZ, so it is one idler bearing.
- ✅ **Forearm M2.5 → M2 × 8 self-tapping** (plates and side covers): M3 would leave only 0.25 mm of wall beside
  its pilot hole, so M2 (the servo-tab screw) was used instead. One screw for the whole bay.
- ✅ **Fan screws M3 × 14 → M3 × 16** (from the kit): they poke 2 mm into the 5 mm plenum.
- ✅ **Thumb `cmc_flex` on MR84ZZ + printed axle:** already in Fusion (checked in "Forearm" → Palm v2): the body
  "Thumb rotate" has two Ø 8.1 × 2.9 seats on the cmc_flex axis (inner gap 7.2), "Thumb end" has two Ø 3.96 × 2.9
  stubs on a 6.6 mm block (0.3 side clearance), the same pattern as the finger joints. The old pinned thumb base
  (`pin_cmc_a/b`) is hidden and not on the list.
- ✅ **No DIP linkage pins:** every finger joint uses printed pins and MR84ZZ bearings (owner, 2026-12-14), so
  there are no metal pins in the fingers.

- ✅ **Palm cover:** counted as M2 × 8 from the same pack (owner: screw counts and lengths here are estimates; the
  pack of 150 covers it). The DIP linkage is printed too (printed pins).

Nothing left to change in the CAD for these merges.

## Still to check

- **Finger edge rods:** the Fusion fingers have Ø 2.0 holes; count the rods per finger to firm up the rod length.
- **Horn screw head height** on the horn (the hub has a 1.6 mm pocket for it) and the horn's seat: measure on a delivered servo.
- **Power supply:** RSP-150-5 stock was unclear; RS Norway lists it.
- Links marked "search link" had no fixed product page (AliExpress blocked the search); pick a listing with good reviews.

Keep this file current when a part changes in the CAD (the per-assembly lists in the folder READMEs are the source).
