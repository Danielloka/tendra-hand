# firmware/CLAUDE.md — ESP32-S3 firmware details

> Loaded when Claude works in `firmware/`. Safety rules and the sign convention are in the root `CLAUDE.md` and apply here first: **nothing moves on boot without a command**, all motor outputs LOW as the very first thing in `setup()`, respect coil current and power limits. This is safety-critical code: use Opus for agents that write it.

**The hand's own firmware will be rebuilt** (owner, 2026-12-26). The V0 stepper, `hand_v1` servo, finger-test and tactile-bench firmware are in `archive/firmware/` (details: `NOTES.md` there). Active here: `hls_test` (default env), `wire_test`, `fingertip_v3` + its stub, and the Feetech bus code (`scs_bus.*`, `scs_protocol.h`, `scs_uart_port.h`, `hls_protocol.h`) for the rebuild.

**For the rebuild:** joint order, limits and drum ratios come from `software/tendra/joints.py`; add a test that compares them. Keep the safety design of the old servo firmware (torque off at boot, torque-on holds the measured position, clamped goals, latched faults, current budget, watchdog). The flash still holds calibrations made with the old drums on any board that ran `hand_v1`: never reuse them.

## ⚠️ Pin constraints (ESP32-S3-N16R8)

- **GPIO 35, 36, 37:** wired to the **octal PSRAM** on N16R8. PSRAM stays disabled in every env; leave these pins free.
- **GPIO 0:** strapping pin; LOW at reset means download mode.
- **GPIO 45, 46:** strapping pins, but LOW is their default, so they're OK.
- **GPIO 43:** UART0 TX. The boot ROM prints here, so never put a motor on it. Firmware must not log on UART0 (use USB CDC).
- **GPIO 48:** often the onboard RGB LED. Don't drive the LED in firmware.
- **GPIO 19/20:** native USB. Never use them for motors.
- All motor outputs must be driven LOW (coils off) as the very first thing in `setup()`.

## Power

- **V1:** 16 HLS3606M (~1.1 A stall each at 5 V) need a 5–6 V supply sized for the torque limits (16 × 830 mA ≈ 13 A worst case), split into branches with 5 A fuses and capacitors; the bench uses a 5 V / 3 A adapter (firmware budget `G` 2500 mA). The HLS cuts out by itself after 2 s above 80 % load (register 53), so keep loop pretension low.

## HLS3606M hardware notes

The new palm/wrist/forearm (`hardware/cad/`) uses 18 × HLS3606M (16 hand + 2 wrist). Hand servos: one HLS per joint, flexor and extensor on one ratchet spool (r 5); the joint's direction sign comes from calibration (`C i dir`; on some slots the extensor runs on the hub groove, see `hardware/cad/forearm/layout.py`). **Wrist (lead-screw drive since 2026-12-13):** servos 17/18 under the wrist turn ~6 screw turns over the range (multi-turn, **not kept at power-off**), homed straight at power-up, no sensors (the older MT6701/AS5600 idea belonged to the cable wrist); torque limit ~60 % (nut force). Needs multi-turn support in the firmware first.

## HLS3606M bench test (env `hls_test`, 2026-12-15)

- Owner has 3 HLS3606M on the bench (URT board, 5 V supply). Own main in `src/hls_test/`, reuses `scs_bus.cpp` with HLS/STS little-endian registers (map in the file; the spec sheet only confirms addr 44 = target torque, 53 = Km, mode 0 = position). UART1 TX 17 / RX 18, 1 Mbps. Commands: `firmware/README.md` ("HLS3606M bench test"). Bench 2026-12-15: torque value at 44 ≈ 6.5 mA per unit (current plateaued at ~520 mA with 80); speed registers count 50 ticks/s per unit. The servos ship with angle limits 0..0 (multi-turn); `limits <id> 0 4095` makes them normal position servos.

## Fingertip v3 firmware (env `fingertip_v3`, 2026-12-23, not run on hardware)

- STM32G031G8U6, bare CMSIS, `src/fingertip/`; no motors. Pins must match `hardware/electronics/fingertip_v3_flex/layout.py` (tested). Reviewed by firmware-safety-reviewer.
- **Boot stub (2026-12-24):** page 0 = `src/fingertip_stub/`, frozen as `stub.hex`, never touched by an update; firmware linked at 0x08000800 with a CRC in its vector table. The stub gives the 100 ms update window and starts only a firmware with a good CRC, so a closed tip can always be updated. Flash `tip.bin` with `tendra.tip_update`, never `firmware.bin` or stm32flash. It survives half-written flash words (NMI handler; the updater writes the app's first block last). **Never glue a tip with `rom=` below 53.** First-board tests: `README.md`. `test/host/emulate_tip.py` runs the real binary in an emulator.
- First board: `I` shows `rom=` (ST's loader version): below 53 a pressed pad can block an update, because PA3 = row R3.
- To check on the first board: Hall status stays 0, grid DMA re-arms, SCL rise time, film above 1.5 kΩ per cell (15 mA pin limit).

## Serial link

Native USB CDC. The baud rate setting is ignored for native USB (it always runs at USB speed), but keep it at 921600 for tools that need a value.

## Finger wire bending test (`wire_test`, 2026-12-24)

- Up to 3 rigs from `hardware/cad/wire_tray/`: micro servos on GPIO 4–6 (no pulses before `G`), broken-wire interrupts on GPIO 15, 16, 7. Own `main` in `src/wire_test/`. Every env lists its own folder in `build_src_filter`.
