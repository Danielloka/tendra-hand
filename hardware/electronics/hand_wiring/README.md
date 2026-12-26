# Wiring: fingertip → palm → PC

> **Paper design (2026-12-24).** Nothing is built. Two things must be proven first: the wire's life (cycle test) and USB beside the
> servos (noise test). Calculations: `research/experiments/2026-12-24-finger-wiring/`.

```
fingertip ──4 wires──▶ palm hub (RP2350) ──1 USB cable, 4 wires──▶ wrist ──▶ PC
 GND 3V3 TX RX          ×5 fingers                                 (the servo bus stays separate)
```

## Why this way

- **Wires break where they bend sharply, many times.** So every joint gives the wire a small loop that opens and closes gently, instead
  of a crossing at the axis or a stretch over the back. Calculated strand strain: ±0.09 %, against ±1.2 % when crossing at the axis.
- **The brain in the fingertip already turns ~100 signals into 4 wires.** The hub in the palm turns 5 × 4 wires into 4, so the wrist
  carries one thin cable, not 20 wires.
- **A fault stays in one finger.** The hub feeds each finger through its own current limiter.

## 1. In the finger: a side tray at each joint

On the finger's **thumb side (+x)**. The DIP bar uses the other side, and no tendon runs here.

| At DIP, PIP and MCP | |
|---|---|
| Round tray on the joint axis | wire space radius 6.6 mm, outside 7.2 mm |
| Thickness | floor 0.3 + wires 0.9 + gap 0.1 + lid 0.6 = **1.9 mm** on that side |
| Clamp on the moving side (u back, v toward the tip) | (+1.5, +6.2) |
| Clamp on the fixed side | (−2.0, −6.1), leaving 30° toward the palm side |
| Free wire between the clamps | **14.3–14.8 mm** (13.8–15.6 works) |
| Smallest bend | R 2.6 mm |
| Drag on the joint | 0.5–2.6 mN·m, at most ~1 % of the joint's torque |

- The lid is an arm of the next bone's plate. Everything **lays in from the side**: no threading, and a wire can be replaced.
- **Sideways knuckle joint:** the wire runs straight behind its axis, 18 mm free, so it only bends ±15°.
- **Wire:** 36 AWG with 26 strands of 0.025 mm, FEP, Ø0.33 mm (Daburn 2420/36). Many thin strands is what makes it last. Solid or
  7-strand wire of the same size will not.
- **No connector in the finger** (2026-12-24). A pocket for one would leave 1.4 mm of bone, and a connector is one more thing that can
  fail. One unbroken wire from tip to palm; to swap a tip, open the lids, lift the wires out and unsolder them at the hub.
- The wires are soldered to pads on the tip board; its JST tail is cut off (bench version: use the tail).
- ⚠️ **Connect by name, never by position.** The order differs: solder pads **3V3, GND, TX, RX**; tail connector **GND, 3V3, TX, RX**.
  Swapping 3V3 and GND can destroy the tip. Check with a multimeter before the first power-on. TX and RX are named from the tip's side.

**Not the hollow pin** (the older plan, a Ø4.1 hole in the middle phalanx): its length change is 0, but there is little room to twist
at DIP and PIP, and at the MCP the PIP tendons already use the axis. The hole is no longer needed.

**Thumb:** the same trays at `ip`, `mcp_flex` and `cmc_flex`. At **`cmc_rot`** there is no hidden way through the present base: an open
50 mm loop on the back of the hand behind a smooth guard. This is the most exposed part of the harness.

## 2. In the palm: the hub

- **RP2350**, one UART per finger at 2 Mbaud, time-stamps every frame. First a Pico 2 on the bench, then a 40 × 18 mm carrier with a
  soldered Waveshare RP2350-Tiny.
- Per finger: TPS22945 switch (off by default, limits at 100–200 mA), TPD4E05U06 ESD protection, 220 Ω in both data lines (the TX one
  sits on the tip board, so a short *inside the finger* is also safe). Finger wires are soldered to the hub, with a clamp.
- Two regulators: a shorted finger can't stop the hub. Hub hangs → watchdog → all tips restart.
- **Room: a raised pod on the back cover** (owner, 2026-12-24), in the CAD: `palm_cover_hub.stl`, see
  [`../../cad/palm/`](../../cad/palm/README.md)). Board at x −63…−23, z 14.4…32.4, 8.1 mm deep. Only the cover changes, no screw moves.

| | Index | Thumb | Middle | Ring | Little |
|---|---|---|---|---|---|
| RX from tip / TX to tip | GP0 / 1 | GP2 / 3 | GP4 / 5 | GP6 / 7 | GP8 / 9 |
| Power on | GP10 | GP11 | GP12 | GP13 | GP14 |

**Every finger's serial port runs in the RP2350's PIO blocks**, not its two hardware UARTs: five ports are needed, and the RX/TX order above
is not the hardware one (GP0 is TX there). 10 of the 12 PIO state machines are used.

**While a tip is off, its hub TX pin must be low or high-impedance.** A high pin would feed the tip through its RX input, so it would not
really restart. Order: TX low → power off → wait → power on → TX high → send `BOOT` at once if updating (the tip listens for only 100 ms).

GP15 fault, GP26 5 V sense, GP27 tip-supply sense, GP28/29 kept free for a fast slip signal to the ESP32. External 8.2 kΩ pull-downs on
the power pins (the chip's own are unreliable, erratum E9).

**Hub firmware (to write):** two USB serial ports. *Data*: `C3 3C | ver | type | finger | flags | seq u16 | t_hub_us u32 | len u16 |
tip frame unchanged | CRC16`, 405 kB/s for five tips. *Service*: straight through to one finger, for `tendra.tip_update`; the hub can
also switch that finger off and on, so a hung tip can be updated without touching the hand. The service port must follow the PC's serial
settings: 2 Mbaud **8N1** for data and the `BOOT` command, then 115200 baud **8E1** (even parity) for the chip's own bootloader.

## 3. Through the wrist

- One 32 AWG twisted quad (5 V, GND, D+, D−) in a 1.5 × 2.0 PTFE tube, in the tendon clamp's **free cell column 5, row 3**. Spare: column 1.
- Clamped at the palm only, with a **free loop of ≥ 15 mm** (R ≥ 10) below the comb: the length changes up to ~10 mm over the wrist's range.
- At most 300 mm unshielded, then a shielded USB cable, away from the servo cables.
- **Servo current must never return through the sensor ground.** The hub gets power and ground only from its USB cable.
- If USB drops out while servos stall: isolator first, then RS-485 (plan B).

## 4. Prove it, in this order

| # | Test | Pass |
|---|---|---|
| 1 | **Bending** (rig and firmware ready to print and flash: [`../../cad/wire_tray/`](../../cad/wire_tray/README.md)): one printed joint with the real tray, hobby servo, −5…95° at 1 Hz, ~28 h. 3 × 36 AWG, 3 × 40 AWG, and one Ø0.2 solid wire that *should* break | 100,000 cycles on all three, resistance change < 5 %, no opens > 10 µs. If the solid wire survives, the rig is too gentle |
| 2 | **Hub speed:** a second Pico plays five fake tips for 1 h | 0 lost frames, ≥ 500 kB/s |
| 3 | **Faults:** short 3V3, TX, RX to GND; unplug live | the other fingers lose nothing |
| 4 | **Noise:** finger wire and USB beside servo cables, servos stalling | no USB drop-out, no CRC errors |
| 5 | Sideways joint, thumb loop, wrist: same bending test | as 1 |

**Why test 1 is a must:** the calculated life is 33,000 cycles if the strands stick together and 3.6 million if they slide freely. Only the
test tells which. If 36 AWG fails, 40 AWG roughly triples the worst case.

## Still open

- Trays and lids on the finger are in CAD since 2026-12-24: [`../../cad/finger_wiring/`](../../cad/finger_wiring/README.md), 2.0 mm thick there (lid gap 0.2). At the DIP the wires enter the tray at (+4.6, +4.9), and 13.7 mm hangs free behind the sideways axis. The hub board needs 4 notches in its upper edge (see there). The thumb guard and a holder for the hub board are not in CAD. Finger-to-finger gap where a tray meets the next finger's DIP bar: ~3.2 mm left,
  which costs about 0.4° of closing sideways (estimate).
- 32 AWG FEP wire has no source yet. Parts and prices: [`../fingertip_v3_flex/BOM.md`](../fingertip_v3_flex/BOM.md) section 6.
