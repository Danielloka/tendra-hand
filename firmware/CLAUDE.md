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
- **V1:** 16 servos need a 5–6 V supply of ≥ 15 A (e.g. Mean Well LRS-100-5), split into 3 branches with capacitors; the 5 V / 2 A supply is only for v0. SCS0009 backs off by itself after 2 s above 80% load, so keep loop pretension low.

## Firmware v0.1 (V0 steppers, env `tendra_s3`, the default)

- `MotorDriver` HAL (joint-level code never talks to pins directly), `Uln2003Stepper` (half-step, 4076 steps/rev), trapezoidal `MotionProfile` (defaults 800 steps/s, 1600 steps/s², hard cap 1000 steps/s), coils released after 1 s idle, text protocol (`P/J/S/X/R/Z/M/K/V/I`), joint targets clamped to limits. Scale defaults to 1:1 (648.7 steps/rad) until calibrated per joint. (v0 firmware is 0.1.0 in `config.h`; the v1 servo firmware is 0.4.0 in `config_v1.h`.)
- Build: `pio run` in `firmware/`. Motion-profile unit tests run on the PC with `uvx --from ziglang` (command in `firmware/test/host/test_motion_profile.cpp`).

## V1 servo firmware (env `hand_v1_servo`, 0.4.0)

- FE-URT-1 on UART1: ESP32 TX GPIO 17 → URT TX, RX GPIO 18 → URT RX (not crossed), 1 Mbps. Torque off at boot, nothing moves before a command. Extra commands `F` (feedback) and `B` (bus scan). PSRAM could be re-enabled for v1 (no motor pins on 35–37), but isn't yet.
- Servo order and joint list: root `CLAUDE.md` → "Hardware at a glance"; source `include/config_v1.h`. `RealHand` refuses the old 20-servo 0.3.x.
- Joint names and limits in `config.h` / `config_v1.h` must match `software/tendra/joints.py` (tests check it): change both together.

## HLS3606M servos (planned, 2026-12-07; not in the firmware yet)

The new palm/wrist/forearm (`hardware/cad/`) uses 18 × Feetech HLS3606M (16 hand + 2 wrist). The wrist servos turn
~4.9 turns over the wrist range (multi-turn ±7 turns, **not kept at power-off**). At boot, read each wrist crank's
absolute sensor (MT6701/AS5600 on the gear idler, 3.2 idler turns per crank range; two I2C buses or different
addresses): crank = (idler − stored mid) / 3.2, servo position = crank × 17.07 + calibration offset. Write that as the
servo's multi-turn offset **without moving**, then set the wrist servos' torque limit to **50 %** (gear stress).
Hand servos: one HLS per joint, flexor and extensor on one ratchet spool (r 6.5); the joint's direction sign comes
from calibration (on some slots the extensor runs on the hub groove, see `hardware/cad/forearm/layout.py`).

## HLS3606M bench test (env `hls_test`, 2026-12-15)

- Owner has 3 HLS3606M on the bench (URT board, 5 V supply). Own main in `src/hls_test/`, reuses `scs_bus.cpp` with HLS/STS little-endian registers (map in the file; the spec sheet only confirms addr 44 = target torque, 53 = Km, mode 0 = position). UART1 TX 17 / RX 18, 1 Mbps. Commands: `firmware/README.md` ("HLS3606M bench test"). Bench 2026-12-15: torque value at 44 ≈ 6.5 mA per unit (current plateaued at ~520 mA with 80); speed registers count 50 ticks/s per unit. The servos ship with angle limits 0..0 (multi-turn); `limits <id> 0 4095` makes them normal position servos.

## Tactile bench firmware (env `tactile_bench`, 0.2.0)

- MLX90393 fingertip chips over I2C (Wire GPIO 8/9, Wire1 10/11, 400 kHz), own `main` in `src/tactile/`, no motor pins (the two other envs exclude that folder). **Clashes with V0's pins (8-11): unplug the ULN2003 boards** (boot parks all V0 pins LOW, except GPIO 17/18 = pulled-down inputs because they are the V1 servo UART, and refuses to start I2C if SDA/SCL read LOW or below 2.9 V). Wire1 (10/11) is reserved, not used. Power the servo bus off before flashing it. Text commands + binary CRC frames; protocol and bench run: `firmware/README.md` ("Tactile bench"), PC side `tendra.tactile`.

## Finger test bench (env `finger_test`, 2026-12-10)

- One finger on 3 old 28BYJ-48 steppers: M1 `index_mcp_abd` GPIO 15-18, M2 `index_mcp_flex` GPIO 4-7, M3 `index_pip` GPIO 40, 39, 38, 37 (DIP linked to the PIP). **Different pin map from the 8-motor V0 hand.** Own main in `src/finger_test/`, reuses `Uln2003Stepper`; the other envs exclude that folder. Angles are motor shaft degrees, soft limits per motor (`L`), direction flip (`D`), test sequence (`T`). PC keyboard control: `uv run python -m tendra.finger_test`. Commands: `firmware/README.md` ("Finger test bench").

## Serial link

Native USB CDC. The baud rate setting is ignored for native USB (it always runs at USB speed), but keep it at 921600 for tools that need a value.
