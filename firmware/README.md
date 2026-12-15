# Firmware

Low-level motor control running on the **ESP32-S3-N16R8**, built with **PlatformIO** (Arduino framework, C++17).
The PC sends joint targets in radians over **USB-C** (native USB serial). The ESP32 moves the motors there smoothly.

One code base builds firmware for two hands:

| Build env | Hand | Joints | Motors | Config |
|---|---|---|---|---|
| `tendra_s3` (default) | **v0** prototype (thumb + index) | 8 | 28BYJ-48 steppers + ULN2003 boards | `include/config.h` |
| `hand_v1_servo` | **v1** full hand | 20 | Feetech **SCS0009** smart servos on one bus, via the **FE-URT-1** | `include/config_v1.h` |
| `finger_test` | test bench: one finger | 3 | 28BYJ-48 steppers + ULN2003 boards (own pin map) | `src/finger_test/` |

## Build, flash, talk to it

From this folder (`firmware/`), or use the PlatformIO buttons in VS Code:

```bash
pio run                          # build v0 (the default env)
pio run -e hand_v1_servo         # build v1
pio run -t upload                # flash v0 (ESP32 on USB-C); add -e hand_v1_servo for v1
pio device monitor               # type commands, see replies (Ctrl+C to quit)
```

If the upload can't connect: hold **BOOT**, tap **RESET**, release BOOT, and try again.

## How it's built

| File | Role |
|---|---|
| `include/config.h` | v0: **pin map**, joint names/limits (same order as the sim), speed/acceleration defaults |
| `include/config_v1.h` | v1: servo IDs, joint names/limits, calibration defaults, bus pins/baud, speed limits |
| `src/motor_driver.h` | **HAL interface**: one joint actuator, in radians, with optional feedback. The rest of the code only uses this. |
| `src/uln2003_stepper.*` | v0: 28BYJ-48 + ULN2003 driver (half-step), implements `MotorDriver` |
| `src/scs0009_servo.*` | v1: SCS0009 servo driver, implements `MotorDriver` |
| `src/scs_protocol.h` | v1: SCS packet building, checksum, reply parser, register map (pure C++) |
| `src/scs_bus.*` | v1: `ScsBus` — ping, read/write registers, sync write, feedback; over an abstract byte port |
| `src/scs_uart_port.h` | v1: the byte port on an ESP32 hardware UART |
| `src/servo_calibration.h` | v1: joint angle ↔ servo ticks (scale, zero, direction) |
| `src/motion_profile.h` | Smooth motion: accelerate, cruise, brake (trapezoidal profile), handles new targets mid-move. Used by both hands. |
| `src/main.cpp` | Safe startup, main loop, serial command protocol (v0/v1 picked by `TENDRA_HAND_V1`) |
| `test/host/` | Unit tests that run on the PC (motion profile; SCS protocol, bus, calibration and servo driver) |

## Serial protocol (text, one command per line)

The same protocol for both hands; only the number of joints *N* changes (v0: 8, v1: 20).
Joints are numbered **1–N = motors M1–MN** (v1: motor number = servo ID). Angles are in **radians**, and **positive = closing the hand**.

- v0 joints: `index_dip, index_pip, index_mcp_flex, index_mcp_abd, thumb_ip, thumb_mcp, thumb_cmc_flex, thumb_cmc_rot`
- v1 joints: `index_dip, index_pip, index_mcp_flex, index_mcp_abd, thumb_ip, thumb_mcp_flex, thumb_cmc_flex, thumb_cmc_rot, middle_dip, middle_pip, middle_mcp_flex, middle_mcp_abd, ring_dip, ring_pip, ring_mcp_flex, ring_mcp_abd, little_dip, little_pip, little_mcp_flex, little_mcp_abd`

| Command | Meaning | Reply |
|---|---|---|
| `P q1 … qN` | set all N targets | `OK` (v1: `OK offline <mask>` if some servos don't answer; those don't move) |
| `J i q` | set target of joint *i* | `OK` (v1: `ERR joint offline`) |
| `S` | status | `S q1 … qN moving_mask`. v0: counted steps. **v1: measured positions** (real → sim) |
| `F` | feedback, per joint `q,load,temp,volt` | `F 0.1234,12.5,31,5.0 …`; `nan,0,0,0` if the joint has no data (always on v0). *load* is % of max torque, positive = pulling toward closing; *temp* °C; *volt* V |
| `X` | stop all, smoothly | `OK` |
| `R` | release all: v0 coils off, **v1 torque off** (joints go limp) | `OK` |
| `Z` | current pose = zero | `OK` |
| `M i n` | raw move joint *i* by *n* native units, **ignores joint limits** (calibration). v0 steps (max ±4096), v1 servo ticks (max ±300, still kept inside 0–1023) | `OK` |
| `K i s` | set joint *i* scale in native units per joint radian (v0 steps/rad, v1 ticks/rad) | `OK` |
| `V i v a` | max velocity (rad/s) and acceleration (rad/s²) of joint *i* (`0` = all) | `OK` |
| `B` | **v1 only:** scan the bus (IDs 0–253, ~0.4 s) | `B 1 2 3 …` (IDs that answered) |
| `I` | firmware info + scales | v0: `I tendra-hand fw 0.1.0 joints=8 name:scale …`; v1: `I tendra-hand fw 0.4.0 hand=v1-servo joints=16 name:ticks_per_rad:zero_ticks:online …` |

Targets are clamped to the joint limits. v0: coils switch off after 1 s without motion. v1: servos keep holding (torque on) until `R`.

## v1: SCS0009 servos

### Wiring (FE-URT-1 as signal converter)

| ESP32-S3 | FE-URT-1 | Notes |
|---|---|---|
| GPIO **17** (UART1 TX) | TX | |
| GPIO **18** (UART1 RX) | RX | |
| GND | GND | common ground with the servo supply |

GPIO 17/18 are ordinary pins: not strapping pins (0, 3, 45, 46), not native USB (19/20), not UART0 (43/44), not flash/PSRAM (26–37), not the RGB LED (48). Change them in `config_v1.h`.
Some FE-URT-1 boards have TX/RX **silk-screened the wrong way round**: if `B` finds nothing, swap the two wires.
The FE-URT-1 switches the half-duplex bus direction by itself. If it echoes our own bytes back to RX, `ScsBus` skips the echo automatically.
Bus: **1,000,000 baud**, 8N1 (the SCS0009 default). Every servo needs a unique ID = its motor number (1–20); set IDs one servo at a time with Feetech's FD software over the FE-URT-1's USB port.
Power the servos from their own supply (SCS0009: 4–7.4 V). 16 servos under load draw several amps: size the supply and wiring for it, and keep the ESP32 on USB.

### How it moves

- Each servo has an **absolute position sensor** (0–1023 ticks over ~300°, ≈195.6 ticks/rad, centre 512). No homing is needed; the firmware always knows where each joint is.
- The firmware ramps each goal with the same trapezoidal profile as v0 (one tick at a time, ≤ 400 ticks/s) and streams the goals of all moving servos every **20 ms** in one **SYNC WRITE** packet. So even a big target jump becomes a smooth, speed-limited move.
- As a second limit, every goal carries the servo's **goal speed** register (`kServoGoalSpeed`, never 0, because 0 means "full speed").
- Feedback (position, load, voltage, temperature) is read from one servo every 2 ms, round robin (all 20 in ~40 ms). A servo that misses 3 replies counts as **offline** and is only retried once per second.

### Calibration: joint angle ↔ servo ticks

`ticks = zero_ticks + (invert ? -1 : 1) · ticks_per_rad · q`, with `ticks_per_rad = servo_per_joint · 195.57`.

- `servo_per_joint` = servo radians per joint radian = *r*<sub>joint drum</sub> / *r*<sub>spool</sub> (same tendon length both sides). Set from the design (since 0.4.0): 5 mm spools on every servo, so **1.4** for finger `mcp_flex` (7 mm drum), **1.5** for `thumb_cmc_rot` (7.5 mm) and **1.2** for the rest (6 mm); calibrate per joint once built. The finger DIPs have no servo (coupled to the PIP), so V1 has 16 servos for 20 joints.
- `zero_ticks` = servo reading with the joint straight. Default 512 (servo centred when the tendon is tied).
- `invert` if more ticks opens the joint.

### v1 safety rules

- **Never moves on boot.** `setup()` broadcasts *torque off* to every servo, then switches each one off again and reads its position. Nothing moves until a `P`/`J`/`M` command.
- On the first command, a joint's goal is first set to **where it is now**, then torque comes on, then it ramps to the target. No jump.
- A servo that has **never answered cannot be switched on** (its position is unknown): `J`/`M` reply `ERR joint offline`.
- `R` = torque off for all (broadcast + each servo). `X` = smooth stop, holding position.
- The firmware only writes the SRAM registers (torque, goal position/time/speed). It never writes EPROM (ID, baud, angle limits).

### v1 first power-on checklist

1. Flash `hand_v1_servo` with **only USB connected**. Send `I`: 20 joints, all `:0` (offline).
2. Power the servos. Send `B`: it should list the IDs you connected. Send `I` again (online joints end in `:1`) and `F` to see positions, voltage and temperature.
3. Straighten the joints by hand (they are limp), then send `Z`, then `I`; copy the `zero_ticks` values into `config_v1.h`.
4. One joint at a time: `M i 30` (≈9° at the servo), then `M i -30`. Check that the right joint moves and **positive closes** it; otherwise set `invert = true` in `config_v1.h`.
5. Calibrate scale: `M i 150`, measure the joint angle, then `K i <150 / angle_in_rad>`. Write it into `config_v1.h` as `servo_per_joint = value / 195.57`.
6. Only then use `J i q` / `P ...`. Keep `R` ready (and a power switch).

## Safety rules (v0 steppers)

- At boot, all motor pins go LOW and **nothing moves until a command arrives**.
- **PSRAM must stay disabled**: GPIO 35–37 drive motors 6 and 7 (see `platformio.ini`).
- Steppers are open loop: the firmware *counts* steps. Straighten all joints by hand before power-up (or send `Z` after straightening).
- Stay near a power switch during first tests. A tendon that is too tight or a wrong direction can pull hard.

## First power-on checklist (v0, one motor at a time)

1. Flash with **only USB connected** (motor power off). Open the monitor and send `I`, which should list 8 joints.
2. Connect the motor power. Straighten all joints by hand, then send `Z`.
3. For each motor: send `M i 200` (a small move, ~18°), then `M i -200`.
   - Check that the right joint moves and that **positive closes** the joint. If it opens instead, set `invert = true` for that joint in `config.h`.
4. Calibrate scale: send `M i 1000`, measure the joint angle (in degrees), then `K i <1000 / angle_in_rad>`. Write the value down (it'll go into `config.h`).
5. Only then use `J i q` / `P ...` with real angles.

## Finger test bench (env `finger_test`)

A small test firmware for **one finger on three 28BYJ-48 steppers** (own `main` in `src/finger_test/`, same smooth stepper driver as the v0 hand). Nothing moves until a command.

| Motor | ULN2003 IN1–IN4 → GPIO | Joint |
|---|---|---|
| 1 | 15, 16, 17, 18 | `index_mcp_abd` (sideways) |
| 2 | 4, 5, 6, 7 | `index_mcp_flex` (knuckle) |
| 3 | 40, 39, 38, 37 | `index_pip` (the DIP is linked to it) |

```bash
pio run -e finger_test -t upload                # flash (only USB connected)
uv run python -m tendra.finger_test             # keyboard control from the repo root
```

Keyboard: `q/a`, `w/s`, `e/d` jog motors 1/2/3 (+/−), `1 2 3` = step 2/10/30°, `t` test, `z` zero, space stop, `r` release, `0` back to zero, `l` limit setup, `:` raw command, `x` quit (releases).

**Limit setup** (finger straight, `z` first): press `l` (limits open to ±360°, step 2°), jog one motor at a time to the end of its joint, press `]` for its max (closed) or `[` for its min (open); the mark applies to the motor you jogged last. Press `l` again: the limits go to the firmware and are saved in `~/tendra-data/finger_test_limits.json` (with each motor's direction), loaded on every start. `t` then runs to 80 % of them. Safety: `t` and `l` only work after `z` in that session; during setup only the jog keys, `[ ]`, space, `r`, `i`, `l`, `x` work (2° steps); setup only ends when the firmware accepts all three limits; the firmware refuses `T` while any limit span is over 180°, and `D` resets that motor's limits to ±15°.
Or type commands in `pio device monitor`. Angles are **motor shaft degrees** (the tendon ratio isn't calibrated):

| Command | Meaning |
|---|---|
| `1 <deg>` `2 <deg>` `3 <deg>` | jog motor n (relative, max ±360°) |
| `G a b c` | go to absolute positions |
| `T [pct]` | test sequence to *pct* % of each motor's soft limits (default 80), from the zero pose: each motor alone, then a curl with a sideways wiggle; any command ends it after the current move |
| `X` / `R` | stop smoothly / brake, then coils off |
| `Z` | current pose = 0 (straighten the finger by hand first) |
| `V <deg/s>` | speed (default 70, motor cap ~88) |
| `L n min max` | soft limits of motor n, within ±360° (default: abd ±45°, mcp and pip −15…120°); refused if the motor is outside the new range |
| `D n` | flip motor n's direction (when stopped; pose becomes 0) |
| `S` / `I` | status / info |

First run: flash with motor power off; straighten the finger, power the motors, `Z`; jog each motor with a small step (`2` key, then `q`, `w`, `e`) and check it **closes**; if not, `D n`. Then set the real limits (limit setup above) and run `t`. Coils switch off after 1 s idle.

⚠️ This pin map is **not** the 8-motor v0 hand's (GPIO 15-18 is `index_pip` there): only flash `finger_test` onto the finger rig, and `tendra_s3` onto the hand. `I` says which one is running. Keep the FE-URT-1 unplugged (GPIO 17/18 are its UART on v1).

## HLS3606M bench test (env `hls_test`)

A test firmware for a few loose **Feetech HLS3606M** servos (own `main` in `src/hls_test/`, reuses the SCS bus code: same packets, but HLS registers are little-endian). Nothing moves until a command; at boot it only sends "torque off" to all servos.

**Wiring:** ESP32-S3 GPIO 17 (TX) → URT `TX`, GPIO 18 (RX) → URT `RX`, ESP32 GND → URT GND. 5 V supply → URT power input (servos take 4.5–7.4 V; about 1.1 A each when stalled at 5 V). Servos plug into the URT's TTL ports (3-pin: GND, V, signal). **URT-2: set the signal-level switch to 3V3** (the other side, VCC 5V, would put 5 V on the ESP32's pins); leave the other two header pins unconnected. The ESP32 is powered by USB only; never feed the servo supply into the ESP32.

```bash
pio run -e hls_test -t upload        # flash (servo power can stay off)
pio device monitor                    # then type commands
```

| Command | Meaning |
|---|---|
| `scan` | list the servos on the bus (ID, model, mode) |
| `id <old> <new>` | change an ID (saved in the servo). **All ship as ID 1: connect one servo at a time** |
| `info <id>` | settings + live feedback |
| `limits <id> <min> <max>` | angle limits in ticks (saved in the servo). **They ship with 0..0 = multi-turn mode, which this test refuses to move:** run `limits <id> 0 4095` once per servo |
| `on <id>` / `off [id]` | torque on (holds where it is, no jump) / off (all if no id) |
| `move <id> <deg>` / `jog <id> <deg>` | absolute / relative move, degrees from the centre (2048), clamped to ±`limit` |
| `test <id\|all>` | 0, +45, −45, +90, −90, 0° with feedback; `all` tests the found servos one at a time |
| `all <deg>` | scan, then move every servo found (max 3) to an angle **together** (one broadcast SYNC WRITE, so they start at the same moment) |
| `test sync` | the test steps with all servos moving together |
| `sweep [n]` | all servos together, `n` times (default 2, max 5) to +170° and −170° at 360°/s, then back to 0. Uses its own speed, angle and torque (the most the 2.5 A budget allows: 128 for 3 servos) for this run only |
| `spin [n]` | all servos together turn `n` **full turns** forward, then the same back (default 2, max 5), at 360°/s. Switches them to wheel mode (constant speed) in RAM only, counts the turns from the position feedback, and puts them back in position mode with torque off at the end or on any abort. **Nothing on the horns** |
| `turn <id\|all> <deg>` | turn by any amount, 10–1800° either way (up to 5 turns), in wheel mode at the set speed (short turns go slower so they can stop in time), then torque off and back in position mode. Always prints how far each servo turned, also after an abort. The motor board's ±720° slider uses it |
| `pose <deg\|x> ...` | one angle per found servo (in ID order), all moved together; `x` leaves that servo alone (e.g. `pose 30 x -30`) |
| `fb` | one compact feedback line per servo: `FB id deg deg/s load% mA V °C torque error` (used by the motor board) |
| `watch <id>` | stream position, speed, load, current, voltage, temperature (Enter stops) |
| `speed <deg/s>` / `torque <1..170>` / `limit <deg>` | defaults 90 deg/s, 80 (× 6.5 mA ≈ 0.5 A), ±90° |
| `vmin <V>` | voltage abort threshold, 4.2–5.5 V (default 4.5; the servo cuts off at 4.0) |

Press Enter during a test to switch every servo off. A move warns on each reading below `vmin` (4.5 V) and aborts (torque off) after 3 in a row, on a servo error, a stall (load > 70 % for 0.5 s while the servo is almost not turning) or a timeout (1.5 × the move time at the set speed + 2 s). `all` and `test sync` refuse when servos × torque could pass 2.5 A (3 servos: torque ≤ 128). Only servos in mode 0 with real angle limits are moved.

**Motor board (browser UI):** open `firmware/tools/hls_board.html` in **Chrome or Edge** (they support Web Serial), close `pio device monitor` first, click **Connect** and pick the ESP32's port. Sliders and live gauges per motor, settings with a torque → force estimate, "all together" buttons, a ±720° multi-turn slider (keeps a running count of turns), play modes (teach & play poses, puppet = the others copy a motor you turn by hand, wave, random dance), a serial console and short "learn" notes. It sends only the commands above, one at a time (the firmware prints `READY` after each), so every firmware check still applies. **STOP / Esc** sends a bare newline (aborts any move, torque off), then `off`.

## Tactile bench (env `tactile_bench`)

Reads **MLX90393** magnetometer chips (the sensing fingertip: 4 pad chips 0x0C-0x0F + tip 0x10, or 1-2 breakouts; Adafruit 4022 ships at **0x18**) over I2C and streams them to the PC. It has its own `main` (`src/tactile/`), **drives no motor or other output**, and nothing streams until you send `start`. Build: `pio run -e tactile_bench` (flash only with the motor boards unplugged, see pins).

- **Pins:** I2C `Wire`: SDA GPIO 8, SCL GPIO 9, 400 kHz; GPIO 10/11 are reserved for `Wire1` but **Wire1 is not used yet**; 3V3 pull-ups (2.2 k) on the finger side. Free on `hand_v1_servo` (uses only 17/18). **Clashes with V0** (steppers use 8-11; V0 leaves only GPIO 3 and 44 free), so unplug the ULN2003 boards. As a backup, boot parks every V0 motor pin LOW first (like the motor firmware), then checks SDA/SCL with pull-ups: if either reads LOW (a ULN2003 input or a stuck bus) it prints `ERR SDA/SCL pulled low ...`, drives both LOW, does not start I2C and only answers `info`, `stats` and `stop`. GPIO 17/18 (the V1 servo UART) are only set to pulled-down inputs, never driven. On pins with an ADC (GPIO 1-10) the check measures the voltage and refuses below 2.9 V, because the fingertip's pull-ups lift a ULN2003 input to about 2.4 V. A refused board still answers `info`, `stats` and `stop`. **Power the servo bus (V1) off before flashing `tactile_bench`.** Change with `-DTACTILE_SDA=..`.
- **Chips:** auto-detected at boot (`0x0C-0x1B`), optional TCA9548A mux at 0x70 (`mux on`, then `scan`; 8 channels). Up to 32 chips.
- **Modes:** `burst` (default: chips convert by themselves, a scan is just the reads; chip limit ~490 Hz at DIG_FILT 2, bus limit ~650 Hz for 5 chips) and `single` (SM to all, one wait, read all: fresh samples, ~260 Hz for 5 chips).
- **Settings:** (OSR/DIG_FILT pairs the datasheet forbids, (0,0), (1,0), (0,1), are rejected) `GAIN_SEL 0`, `RES 0`, `OSR 0`, `DIG_FILT 2` (range +-24.6 mT XY, +-39.6 mT Z; recommended by the magnet study). RES 2/3 are refused (offset-binary data not decoded).

Text commands (one per line, replies start with `OK` or `ERR`, detail lines with `#`):

| Command | Meaning |
|---|---|
| `info` | version, pins, chips, mode, settings |
| `scan` | stop streaming, re-detect chips (`mux on` / `mux off` first for the mux) |
| `addrs 0c 0d ...` | scan only these hex addresses 08..77 (no mux) |
| `start [hz]` | stream at `hz` (0 = as fast as possible, or 1..2000; anything else is rejected) |
| `stop` | stop streaming |
| `mode bin` / `text` / `burst` / `single` | output format / chip mode |
| `set gain 0-7`, `set res 0-1`, `set osr 0-3`, `set filt 0-7` | chip settings (all chips) |
| `recover` | free a stuck I2C bus (9 SCL pulses + STOP), restart chips; also done automatically (max once a second) when every chip fails |
| `stats` | frames, achieved Hz, overruns, dropped frames (USB buffer full), bus recoveries, longest scan, per-chip counters (`not_ready` = polled faster than the chip converts) |

Output: **binary frames** (default) or, with `mode text`, one line per scan: `S <seq> <t_us> | <addr> <x> <y> <z> | ...` in microtesla, plus `# <hz> Hz` once a second. The achieved rate is in `stats` and in the text mode.

Binary frame, little endian: `A5 5A` sync, version (1), n chips, seq u32, t_us u32 (wraps at 71 min), cfg0 = `GAIN<<4 | RES`, cfg1 = `FILT<<2 | OSR`, then per chip 9 bytes `mux_ch (0xFF = none), addr, status, x i16, y i16, z i16` (raw ADC counts; status = MLX90393 status byte with bit 7 = our "read failed" flag), then CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over everything after the sync. Raw counts are sent (not microtesla) so a frame stays small (61 bytes for 5 chips = ~18 kB/s at 300 Hz) and the PC applies the sensitivity table for the gain/res in the header. Format source: `src/tactile/tactile_frame.h`; PC side: `software/tendra/tactile.py`.

PC bench test: `uv run python -m tendra.tactile --port COMx --hz 200 --plot --log run.npz` (keep the tip free for the first second: it sets the baseline). `--fake` runs the same without hardware. The frame test on the PC is `test/host/test_tactile_frame.cpp` (prints the golden frame the Python tests compare against).

## Host tests

Run from `firmware/` (a throwaway C++ compiler from the `ziglang` Python package, no install needed):

```bash
uvx --from ziglang python -m ziglang c++ -std=c++17 -O2 -w -Isrc test/host/test_motion_profile.cpp -o .pio/test_motion_profile.exe && .pio/test_motion_profile.exe
uvx --from ziglang python -m ziglang c++ -std=c++17 -O2 -w -Isrc -Iinclude test/host/test_scs.cpp src/scs_bus.cpp src/scs0009_servo.cpp -o .pio/test_scs.exe && .pio/test_scs.exe
```

`test_scs.cpp` checks packet bytes and checksums against hand-computed values, the reply parser (noise, bad checksums), `ScsBus` against a fake servo bus with and without echo, angle ↔ tick conversion, and the servo driver's boot safety, ramp speed and limit clamping.

## Sources and licenses

The SCS code here is written from scratch (Apache-2.0, like the rest of the firmware). The protocol and register map were taken from Feetech's documentation and read (not copied) from the official [FTServo_Arduino](https://github.com/ftservo/FTServo_Arduino) library (`SCS.cpp`, `SCSCL.h/.cpp`). No third-party code is vendored.
