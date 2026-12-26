# V3 wrench board (4 × TLI493D-W2BW, Qwiic)

Sensor board of the fingertip v3 prototype (`hardware/cad/fingertip_v3/`). Generated, never edited by hand:

`"C:/Users/07dan/AppData/Local/Programs/KiCad/10.0/bin/python.exe" gen_board.py --fab`

## Ordering at JLCPCB
- **Standard PCBA** (Economic doesn't take 0.6 mm boards or 0.4 mm ball spacing), **ENIG**, green mask, 0.6 mm, vias **tented**, outline tolerance ±0.1.
- Standard PCBA needs a panel of at least 70 × 70 mm with rails and fiducials. Let JLC panelise it: **routed edges and mouse bites, not V-cut**, breakaway tabs only on the wide tail.
- U1–U4 look the same but are four different parts (`fab/bom.csv` notes). Nearly no stock at JLC on 2026-12-22: consign them.
- Tick "confirm parts placement". Each chip's index dot must sit at the white silkscreen dot. A chip turned 180° can take down the whole bus, and it can't be fixed by hand. Assemble 2 boards first.

## First power-on and firmware
- Never plug or unplug it live: VDD max is 3.5 V. Measure the ESP32 board's 3V3 first. Check 3V3–GND for a short, then use a supply limited to 50 mA; expect < 25 mA.
- After every power-up and every ESP32 reset, send the I²C reset: `S FF P, S FF P, S 00 P, S 00 P`, wait 30 µs.
- Master-controlled mode, `CA = 1`, `INT = 1` (the /INT balls are open, which is fine), full range ±160 mT. Work out the parity bit per chip variant.
- Start at 100 kHz, then 400 kHz. Look at the rise time on a scope before going faster. Address 0x78 is skipped by many bus scanners.

Reviewed by the electronics-reviewer (2026-12-22): ball map, land pattern, rotation, Hall point side, addresses and Qwiic order verified against the datasheet.
