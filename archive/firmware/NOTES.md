# firmware/CLAUDE.md — ESP32-S3 firmware details

> Loaded when Claude works in `firmware/`. Safety rules and the sign convention are in the root `CLAUDE.md` and apply here first: **nothing moves on boot without a command**, all motor outputs LOW as the very first thing in `setup()`, respect coil current and power limits. This is safety-critical code: use Opus for agents that write it.

## Motor ↔ joint ↔ pin map (V0)

Sign convention: **positive = closing the hand, negative = opening.** `q = 0` means the joint is straight (manual homing pose). Details in the root `CLAUDE.md`. The physical motor direction for "positive" must be verified per motor during calibration.

| Motor | IN1 IN2 IN3 IN4 | Joint (new name) | URDF original | Anatomy |
|---|---|---|---|---|
| 1 | 4, 5, 6, 7 | `index_dip` | Revolute 4 | Index fingertip joint |
| 2 | 15, 16, 17, 18 | `index_pip` | Revolute 3 | Index middle joint |
| 3 | 8, 14, **46**, 9 | `index_mcp_flex` | Revolute 2 | Index knuckle bend |
| 4 | 10, 11, 12, 13 | `index_mcp_abd` | Revolute 1 | Index sideways |
| 5 | 1, 2, 42, 41 | `thumb_ip` | Revolute 8 | Thumb tip joint |
| 6 | 40, 39, 38, **37** | `thumb_mcp` | Revolute 7 | Thumb 2nd joint from tip |
| 7 | **36, 35, 0**, 45 | `thumb_cmc_flex` | Revolute 6 | Thumb 3rd joint from tip |
| 8 | **48**, 47, 21, **43** | `thumb_cmc_rot` | Revolute 5 | Thumb base rotation ("other direction") |

The mapping and the joint directions were confirmed by the owner in the MuJoCo viewer (2026-09-26).

## ⚠️ Pin constraints (ESP32-S3-N16R8)

- **GPIO 35, 36, 37:** wired to the **octal PSRAM** on N16R8. They only work as motor pins if **PSRAM is disabled** in the firmware build. Never enable PSRAM with this pin map. (Planned fix: servo bus.)
- **GPIO 0:** strapping pin; LOW at reset means download mode. The ULN2003 input pulls it low, so the board may fail to boot normally with motor 7 connected. Watch for this.
- **GPIO 45, 46:** strapping pins, but LOW is their default, so they're OK (46 = motor 3 IN3 since 2026-09-29; GPIO 3 is no longer used).
- **GPIO 43:** UART0 TX. The boot ROM prints here, so motor 8 may twitch at reset. Firmware must not log on UART0 (use USB CDC).
- **GPIO 48:** often the onboard RGB LED. Don't drive the LED in firmware.
- **GPIO 19/20:** native USB. Never use them for motors.
- All motor outputs must be driven LOW (coils off) as the very first thing in `setup()`.

## Power

- **V0:** separate **5 V / 2 A** supply for the motors. Each energised 28BYJ-48 draws ~200–250 mA per phase, so 8 motors is close to the limit. Firmware should **release coils of idle motors** and avoid 2-phase-on for all 8 at once.
- **V1:** 16 HLS3606M (~1.1 A stall each at 5 V) need a 5–6 V supply sized for the torque limits (16 × 830 mA ≈ 13 A worst case), split into branches with 5 A fuses and capacitors; the bench uses a 5 V / 3 A adapter (firmware budget `G` 2500 mA). The HLS cuts out by itself after 2 s above 80 % load (register 53), so keep loop pretension low.

## Firmware v0.1 (V0 steppers, env `tendra_s3`, the default)

- `MotorDriver` HAL (joint-level code never talks to pins directly), `Uln2003Stepper` (half-step, 4076 steps/rev), trapezoidal `MotionProfile` (defaults 800 steps/s, 1600 steps/s², hard cap 1000 steps/s), coils released after 1 s idle, text protocol (`P/J/S/X/R/Z/M/K/V/I`), joint targets clamped to limits. Scale defaults to 1:1 (648.7 steps/rad) until calibrated per joint. (v0 firmware is 0.1.0 in `config.h`; the v1 HLS firmware is 0.5.0 in `config_v1.h`.)
- Build: `pio run` in `firmware/`. Motion-profile unit tests run on the PC with `uvx --from ziglang` (command in `firmware/test/host/test_motion_profile.cpp`).

## V1 hand firmware (env `hand_v1_servo`, 0.5.0, variant `v1-hls`, 2026-12-15)

- **HLS3606M** servos (the SCS0009 firmware 0.4.0 is archived in `archive/scs0009_v1/` + git tag `fw-scs0009-v1-0.4.0`; `RealHand` refuses it with a "flash hand_v1_servo" message). Own main in `src/hand_v1/`; everything but `main.cpp` is plain C++ tested on the PC (`test/host/test_hls.cpp`, ~1400 checks; run command in its header). Owner's start (2026-12-15): **3 servos = index finger IDs 1–3**, the other 13 later; the firmware always has all 16 joints, missing ones are offline.
- Bus: FE-URT on UART1, TX GPIO 17 / RX GPIO 18 (not crossed), 1 Mbps. Schedule: one SYNC WRITE of every holding servo's goal block (acc, pos, torque limit, speed backstop) every **10 ms**; in between one servo's 31-byte state block (regs 40..70) per loop, round robin.
- Units in `src/hls_protocol.h` (bench-measured: 6.5 mA per torque unit, 50 ticks/s per speed unit). Ramp: `src/servo_ramp.h` (time-based; the stepper `MotionProfile` is v0 only).
- Owner decisions (2026-12-15): **calibration in the ESP32's flash** (NVS blob with CRC, `C save`; header values are defaults only), **watchdog = hold, then relax** (off until the PC sends `W`; relax = stop + cap 150 mA).
- Protocol 2 = v0's `P J S F X R Z M K V I` + `B T G C W E H N ?`; `F` has 6 fields (`q,load,temp,V,mA,state`). Reference + bring-up checklist: `README.md` ("v1: HLS3606M servos"). PC: `RealHand` methods, `FakeEsp32(hand="v1")` emulates it. Change the protocol in firmware, `FakeEsp32`, `RealHand` and the README together.
- Safety design: torque off at boot (broadcast ×3 + each), torque-on holds the measured position (feedback < 100 ms), only mode 0 with min < max limits is moved, goals clamped to the joint range and the servo's own limits, latched faults (servo error bits, ≥ 75 °C, self-reset, lost), heat derating from 60 °C, supply < 4.5 V / > 7.6 V while holding → all off, current budget (`G`, default 2.5 A, **not stored**) scales torque limits, torque limit 30–720 mA (default 500; 830 only after an ammeter check). `P`/`J` need zero + confirmed direction and the joint inside its calibrated range; joint-space goals clamped to the range + margin; `V` refused mid-move; relax ends only on a motion command (joints re-anchored); `RealHand` turns the watchdog on (2 s + 3 s hold). Never write 128 to register 40. Safety review 2026-12-15 (Opus): all blockers fixed; bench checks still open (goal write vs torque enable, error bits at stall, current unit by ammeter): README step 4.
- Not yet: the wrist (servos 17/18), sync read, the sim actuator strength (still SCS0009 in `sim/convert_v1.py`).

## HLS3606M hardware notes

The new palm/wrist/forearm (`hardware/cad/`) uses 18 × HLS3606M (16 hand + 2 wrist). Hand servos: one HLS per joint, flexor and extensor on one ratchet spool (r 5); the joint's direction sign comes from calibration (`C i dir`; on some slots the extensor runs on the hub groove, see `hardware/cad/forearm/layout.py`). **Wrist (lead-screw drive since 2026-12-13):** servos 17/18 under the wrist turn ~6 screw turns over the range (multi-turn, **not kept at power-off**), homed straight at power-up, no sensors (the older MT6701/AS5600 idea belonged to the cable wrist); torque limit ~60 % (nut force). Needs multi-turn support in the firmware first.

## HLS3606M bench test (env `hls_test`, 2026-12-15)

- Owner has 3 HLS3606M on the bench (URT board, 5 V supply). Own main in `src/hls_test/`, reuses `scs_bus.cpp` with HLS/STS little-endian registers (map in the file; the spec sheet only confirms addr 44 = target torque, 53 = Km, mode 0 = position). UART1 TX 17 / RX 18, 1 Mbps. Commands: `firmware/README.md` ("HLS3606M bench test"). Bench 2026-12-15: torque value at 44 ≈ 6.5 mA per unit (current plateaued at ~520 mA with 80); speed registers count 50 ticks/s per unit. The servos ship with angle limits 0..0 (multi-turn); `limits <id> 0 4095` makes them normal position servos.

## Fingertip v3 firmware (env `fingertip_v3`, 2026-12-23, not run on hardware)

- STM32G031G8U6, bare CMSIS, `src/fingertip/`; no motors. Pins must match `hardware/electronics/fingertip_v3_flex/layout.py` (tested). Reviewed by firmware-safety-reviewer.
- **Boot stub (2026-12-24):** page 0 = `src/fingertip_stub/`, frozen as `stub.hex`, never touched by an update; firmware linked at 0x08000800 with a CRC in its vector table. The stub gives the 100 ms update window and starts only a firmware with a good CRC, so a closed tip can always be updated. Flash `tip.bin` with `tendra.tip_update`, never `firmware.bin` or stm32flash. It survives half-written flash words (NMI handler; the updater writes the app's first block last). **Never glue a tip with `rom=` below 53.** First-board tests: `README.md`. `test/host/emulate_tip.py` runs the real binary in an emulator.
- First board: `I` shows `rom=` (ST's loader version): below 53 a pressed pad can block an update, because PA3 = row R3.
- To check on the first board: Hall status stays 0, grid DMA re-arms, SCL rise time, film above 1.5 kΩ per cell (15 mA pin limit).

## Tactile bench firmware (env `tactile_bench`, 0.2.0)

- MLX90393 fingertip chips over I2C (Wire GPIO 8/9, Wire1 10/11, 400 kHz), own `main` in `src/tactile/`, no motor pins (the two other envs exclude that folder). **Clashes with V0's pins (8-11): unplug the ULN2003 boards** (boot parks all V0 pins LOW, except GPIO 17/18 = pulled-down inputs because they are the V1 servo UART, and refuses to start I2C if SDA/SCL read LOW or below 2.9 V). Wire1 (10/11) is reserved, not used. Power the servo bus off before flashing it. Text commands + binary CRC frames; protocol and bench run: `firmware/README.md` ("Tactile bench"), PC side `tendra.tactile`.

## Finger test bench (env `finger_test`, 2026-12-10)

- One finger on 3 old 28BYJ-48 steppers: M1 `index_mcp_abd` GPIO 15-18, M2 `index_mcp_flex` GPIO 4-7, M3 `index_pip` GPIO 40, 39, 38, 37 (DIP linked to the PIP). **Different pin map from the 8-motor V0 hand.** Own main in `src/finger_test/`, reuses `Uln2003Stepper`; the other envs exclude that folder. Angles are motor shaft degrees, soft limits per motor (`L`), direction flip (`D`), test sequence (`T`). PC keyboard control: `uv run python -m tendra.finger_test`. Commands: `firmware/README.md` ("Finger test bench").

## Serial link

Native USB CDC. The baud rate setting is ignored for native USB (it always runs at USB speed), but keep it at 921600 for tools that need a value.

## Finger wire bending test (`wire_test`, 2026-12-24)

- Up to 3 rigs from `hardware/cad/wire_tray/`: micro servos on GPIO 4–6 (no pulses before `G`), broken-wire interrupts on GPIO 15, 16, 7. **Bench ESP32 only: clashes with the V0 motor boards.** Own `main` in `src/wire_test/`. New folders in `src/` must be excluded in `tendra_s3`'s `build_src_filter` (it starts from `+<*>`).
