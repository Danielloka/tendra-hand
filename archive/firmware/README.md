# Firmware

Low-level motor control running on the **ESP32-S3-N16R8**, built with **PlatformIO** (Arduino framework, C++17).
The PC sends joint targets in radians over **USB-C** (native USB serial). The ESP32 moves the motors there smoothly.

One code base builds firmware for two hands and some test benches:

| Build env | Hand | Joints | Motors | Config |
|---|---|---|---|---|
| `tendra_s3` (default) | **v0** prototype (thumb + index) | 8 | 28BYJ-48 steppers + ULN2003 boards | `include/config.h`, `src/main.cpp` |
| `hand_v1_servo` | **v1** full hand (firmware **0.5.0**, variant `v1-hls`) | 20 (16 servos) | Feetech **HLS3606M** smart servos on one bus, via the FE-URT board | `include/config_v1.h`, `src/hand_v1/` |
| `hls_test` | test bench: a few HLS servos, by hand | – | HLS3606M | `src/hls_test/` |
| `finger_test` | test bench: one finger | 3 | 28BYJ-48 steppers + ULN2003 boards (own pin map) | `src/finger_test/` |
| `tactile_bench` | fingertip sensors, no motors | – | – | `src/tactile/` |
| `fingertip_v3` | the **STM32G031** inside fingertip v3, no motors | – | – | `src/fingertip/` |

The old SCS0009 v1 firmware (0.4.0) is archived in `archive/scs0009_v1/` (not built) and as git tag `fw-scs0009-v1-0.4.0`.

## Build, flash, talk to it

From this folder (`firmware/`), or use the PlatformIO buttons in VS Code:

```bash
pio run                          # build v0 (the default env)
pio run -e hand_v1_servo         # build v1
pio run -t upload                # flash v0 (ESP32 on USB-C); add -e hand_v1_servo for v1
pio device monitor               # type commands, see replies (Ctrl+C to quit)
```

If the upload can't connect: hold **BOOT**, tap **RESET**, release BOOT, and try again.
Only one program can hold the COM port (monitor, Python, the HLS board page, or the upload).

## How it's built

| File | Role |
|---|---|
| `include/config.h` | v0: **pin map**, joint names/limits (same order as the sim), speed/acceleration defaults |
| `include/config_v1.h` | v1: servo IDs, joint names/limits, calibration **defaults**, bus pins/baud/schedule, speed, torque and supervisor limits |
| `src/motor_driver.h` | **HAL interface**: one joint actuator, in radians, with optional feedback. Joint-level code only uses this. |
| `src/uln2003_stepper.*`, `src/motion_profile.h` | v0: 28BYJ-48 + ULN2003 driver (half-step) and its step-by-step trapezoidal profile |
| `src/main.cpp` | v0: safe startup, main loop, serial protocol |
| `src/scs_protocol.h`, `src/scs_bus.*`, `src/scs_uart_port.h` | Feetech bus (all families): packets, checksum, parser, echo skip, sync write; ESP32 UART port |
| `src/hls_protocol.h` | HLS3606M register map (little-endian) and measured units |
| `src/servo_ramp.h` | v1: time-based trapezoidal ramp for streamed servo goals |
| `src/servo_calibration.h` | joint angle ↔ servo ticks (scale, zero, direction) |
| `src/hand_v1/hls_servo.*` | v1: `HlsServo`, one joint (implements `MotorDriver`): torque-on without a jump, clamping, faults, heat derating, servo setup |
| `src/hand_v1/hand.*` | v1: `HlsHand`, the 16 joints, the bus schedule and the supervisor (watchdog, supply, current budget) |
| `src/hand_v1/commands.*` | v1: the text protocol |
| `src/hand_v1/cal_store.h`, `src/hand_v1/main.cpp` | v1: calibration blob in flash (CRC-checked); Arduino glue (USB serial, UART, NVS) |
| `test/host/` | Unit tests that run on the PC (see "Host tests") |

## Serial protocol (text, one command per line)

The same base protocol for both hands; only the number of joints *N* changes (v0: 8, v1: 16).
Joints are numbered **1–N = motors M1–MN** (v1: motor number = servo ID). Angles are in **radians**, and **positive = closing the hand**. One reply line per command.

- v0 joints: `index_dip, index_pip, index_mcp_flex, index_mcp_abd, thumb_ip, thumb_mcp, thumb_cmc_flex, thumb_cmc_rot`
- v1 joints (= servo IDs 1–16): `index_pip, index_mcp_flex, index_mcp_abd, thumb_ip, thumb_mcp_flex, thumb_cmc_flex, thumb_cmc_rot, middle_pip, middle_mcp_flex, middle_mcp_abd, ring_pip, ring_mcp_flex, ring_mcp_abd, little_pip, little_mcp_flex, little_mcp_abd`. The finger DIPs have no servo (a bar couples each to its PIP).

| Command | Meaning | Reply |
|---|---|---|
| `P q1 … qN` | set all N targets | `OK`; v1: `OK offline <mask>` = joints that did not take it (offline, fault, not set up, not calibrated). Those don't move. |
| `J i q` | set target of joint *i* | `OK`; v1: `ERR <joint> <reason>` |
| `S` | status | `S q1 … qN moving_mask`. v0: counted steps. **v1: measured positions** |
| `F` | feedback per joint | v1: `q,load,temp,volt,mA,state` e.g. `0.1234,12.5,31,5.0,320,1`; `nan,0,0,0,0,state` if offline. v0: `nan,0,0,0`. *load* % and *mA* are positive when pulling toward closing. *state* bits: 1 torque on, 2 fault, 4 not set up, 8 derated (heat), 16 offline, 32 not calibrated (zero or direction missing) |
| `X` | stop all, smoothly (keeps holding) | `OK` |
| `R` | release all: v0 coils off, **v1 torque off** (joints go limp) | `OK` |
| `Z` | current pose = zero. v1: every online joint, **only while all are limp** (`R` first) | `OK …` |
| `M i n` | raw move joint *i* by *n* native units, **ignores joint limits** (calibration). v0 steps (±4096), v1 servo ticks (±1024, kept inside the servo's own limits; positive = closing) | `OK` |
| `K i s` | joint *i* scale in native units per joint radian (v1: 100–5000 ticks/rad, only while the joint is limp; also caps its acceleration to what the servo can follow) | `OK` |
| `V i v a` | max velocity (rad/s) and acceleration (rad/s²) of joint *i* (`0` = all). v1: only while the joint stands still | `OK` |
| `I` | firmware info | v0: `I tendra-hand fw 0.1.0 joints=8 name:scale …`; v1: `I tendra-hand fw 0.5.0 hand=v1-hls joints=16 proto=2 cal=flash\|defaults name:ticks_per_rad:zero_ticks:online …` |

v1 only (protocol 2):

| Command | Meaning | Reply |
|---|---|---|
| `B` | scan the bus (IDs 0–253, ~0.4 s); only while all joints are limp | `B 1 2 3 …` |
| `T i mA` | torque (current) limit of joint *i* (`0` = all), 30–720 mA | `OK` |
| `G mA` | supply current budget (500–30000 mA, default 2500 for the bench adapter). **Not stored**: set it after every boot (`RealHand(supply_budget=…)`) | `OK` |
| `C` | show calibration | `C dirty=0/1 flash=0/1 budget=… name:zero:dir:ticks_per_rad:mA:calib:set_up:servo_min:servo_max …` (*calib* 1 = zero, 2 = direction, 3 = both: `P`/`J` allowed) |
| `C save` / `C load` / `C defaults` | store in flash / reload from flash / header defaults (RAM) | `OK …` |
| `C i zero` | joint *i*: zero = here (joint straight, limp) | `OK … zero = <ticks>` |
| `C i dir 1` / `C i dir -1` | joint *i*: +1 = more ticks close it, −1 = more ticks open it (limp). Also *confirms* the direction | `OK` |
| `C i init` | make a **factory servo** (multi-turn, limits 0..0) a position servo with limits 0..4095 (servo EEPROM) | `OK` |
| `C i limits` | write the joint's range + ~4° as the **servo's own angle limits** (EEPROM backstop; needs zero + direction) | `OK … servo limits lo..hi` |
| `C i center` | ramp the horn to the encoder centre 2048, for mounting the spool. Refused once the joint has a zero (tendon on?) | `OK` |
| `W ms [hold_ms]` | watchdog: after `ms` with no command, hold `hold_ms` (default 2000), then relax. `W 0` off, `W` shows it. `RealHand` sets `W 2000 3000` when it connects | `OK` / `W 200 2000 ok` |
| `E` / `E clear` | faults / clear them | `E <system> <joint1> … <jointN>` (joint = fault bits \| servo error bits << 8) |
| `H` | health | `H online=3 holding=0 link=off supply_v=5.02 current_ma=40 … bus_timeouts=… loop_max_us=…` |
| `N old new` | change a servo's bus ID (servo EEPROM); only while all are limp | `OK servo 1 is now ID 2 …` |
| `?` | command list | |

Numbers are parsed strictly: `nan`, `inf`, `1.2x`, a missing or an extra value → `ERR`. Commands are exactly one letter (`PING` is an error, not `P`).
Targets are clamped to the joint limits. v0: coils switch off after 1 s without motion. v1: servos keep holding until `R`.

## v1: HLS3606M servos

### Wiring

| ESP32-S3 | FE-URT board | Notes |
|---|---|---|
| GPIO **17** (UART1 TX) | TX | |
| GPIO **18** (UART1 RX) | RX | |
| GND | GND | common ground with the servo supply |

GPIO 17/18 are ordinary pins: not strapping pins (0, 3, 45, 46), not native USB (19/20), not UART0 (43/44), not flash/PSRAM (26–37), not the RGB LED (48). Change them in `config_v1.h`.
If `B` finds nothing, swap the two wires (some boards are silk-screened the wrong way round), and check that the board is in TTL mode.
Bus: **1,000,000 baud** (the HLS default). Servo power goes into the URT board / the SCS splitters (4.5–7.4 V), **never through the ESP32**. Every servo ships as **ID 1**: give each its joint's ID with `N 1 <id>` while it is the only servo connected.

### How it moves

- Each servo has a **12-bit absolute magnetic encoder** (4096 ticks per turn, ≈651.9 ticks per servo radian, centre 2048). No homing: the firmware always knows where each joint is.
- The firmware ramps every joint with a time-based trapezoid (default 1.5 rad/s, 6 rad/s²; hard cap 3000 ticks/s at the horn) and sends the goals of **all holding servos every 10 ms (100 Hz) in one SYNC WRITE**. Each goal block also carries the joint's **torque limit** (register 44, ~6.5 mA per unit) and a servo-side **speed backstop** (never 0, which would mean "unlimited").
- In between, one servo's whole state (31 bytes: torque on, goal, position, speed, load, voltage, temperature, current) is read per loop, round robin: 16 servos in about 10 ms. A servo that misses 3 replies is **offline** and only retried every 0.5 s.

### Calibration: joint angle ↔ servo ticks

`ticks = zero_ticks + dir · ticks_per_rad · q`, with `ticks_per_rad = servo_per_joint · 651.9` and `dir = +1 / −1`.

- `servo_per_joint` = *r*<sub>joint drum</sub> / *r*<sub>spool</sub>: 5 mm spools, so **1.4** for `thumb_cmc_rot` (7 mm drum, 912.7 ticks/rad) and **1.2** for the rest (6 mm, 782.3 ticks/rad). Measure per joint once built (`K`).
- `zero_ticks` = servo reading with the joint straight. Mount every spool with the horn at the centre (`C i center`, before the tendon goes on), so the joint range sits around 2048, far from the 0/4095 seam.
- Calibration lives in the **ESP32's flash** (`C save`), with a CRC: `I` says `cal=flash` or `cal=defaults`. The header values are only defaults. `C` shows `dirty=1` while there are unsaved changes. The supply budget (`G`) is not stored.

### v1 safety

- **Never moves on boot.** `setup()` starts the servo UART only, broadcasts *torque off* 3×, switches every servo off again one by one and reads it. Nothing moves until `P`, `J`, `M` or `C i center`.
- **Torque on without a jump:** a joint's goal is first set to where it is (feedback must be < 100 ms old), then torque comes on, then it ramps.
- Only servos in **position mode with real angle limits** are moved; factory multi-turn servos are refused until `C i init`. A joint pushed outside the servo's own limits is refused until moved back.
- **Faults latch** and switch that servo off: a servo error bit (voltage, sensor, heat, current, overload), ≥ 75 °C, a servo that switched itself off (reset/brownout), or one that vanished while holding (switched off when it comes back). `E` shows them, `E clear` clears them; the joint stays limp until its next target.
- **Heat:** above 60 °C the torque limit falls to 40 % at 70 °C.
- **Supply:** while anything holds, median servo voltage < 4.5 V for 0.3 s, or > 7.6 V → every servo off (system fault).
- **Current budget** (`G`, default 2.5 A): above it every torque limit is scaled down together, and comes back over ~1 s.
- **Joint targets need a calibrated joint:** `P`/`J` are refused until the joint has a zero **and** a confirmed direction (`C i zero`, `C i dir`), and when the joint is found outside its calibrated range (+ margin), e.g. a wrong zero or a horn across the 0/4095 seam. Raw moves (`M`, `C i center`) don't need it; after a raw move that left the range, `J` is refused until the joint is back.
- The streamed goal of a joint-space move never leaves the joint range (+ ~4°), whatever the ramp does. `V` is refused while the joint moves.
- **Torque limit** per joint, default 500 mA (~45 % of stall), max 720 mA (~65 % by the 6.5 mA/unit estimate; the tendon's cap is ~75 %, raise only after an ammeter check).
- **Watchdog** (off until `W`; `RealHand` turns it on): after the timeout the hand keeps holding for `hold` (a hiccup drops nothing), then **relaxes**: stops and caps every torque at 150 mA. Only a motion command (`P J M X R`, `C i center`) ends it, and every holding joint first holds *where it is now*, so it never snaps back to the old goal at full torque. Polling (`S`, `F`, `H`) feeds the timer but doesn't end a relax. Unknown commands don't feed it.
- Calibration (`Z`, `C i zero|dir`), `B` and `N` are refused while the joint (or any joint) holds. EEPROM is unlocked only for `C i init|limits` and `N`, and always locked again (also when an ack is lost). Register 40 only ever gets 0 or 1 (128 would re-centre the encoder).

### v1 bring-up: the first 3 servos (index finger, IDs 1–3)

Before the tendons: the three servos loose, horns free.

1. Flash `hand_v1_servo` with **only USB connected**. `I` → `hand=v1-hls joints=16 … cal=defaults`, every joint `:0` (offline).
2. **IDs** (they all ship as ID 1). Power on **one** servo, `B` → `B 1`. It becomes `index_pip`: keep ID 1. Next servo alone: `N 1 2` (`index_mcp_flex`). Third alone: `N 1 3` (`index_mcp_abd`). Label them. Then connect all three: `B` → `B 1 2 3`.
3. `F`: three online joints with voltage ~5 V and state `36` (4 = not set up, 32 = no zero) if they are still factory multi-turn. Then `C 1 init`, `C 2 init`, `C 3 init` (or nothing, if you already ran `limits 1 0 4095` in `hls_test`). `C` → `set_up` = 1.
4. **Bench checks (5 min, horns free; they confirm assumptions the firmware makes):**
   - *Goal write vs torque:* `R`, then in `hls_test` write a goal while torque is off and read register 40 (`info 1`): it must stay **off**. (If a goal write switched torque on, a servo that browned out would be re-engaged by the stream and the firmware's reset detection would miss it.)
   - *Error bits:* block a horn by hand during `M 1 300` at the default torque: `E` should stay `0` for the normal stall (a fault there means routine stalls would latch).
   - *Current unit:* an ammeter in the servo supply, horn blocked, `T 1 520`: the meter should read ~0.5 A. Note the number in `research/log.md` (it decides whether 720 mA can go up toward ~830).
5. **Centre the horns:** `C 1 center`, `C 2 center`, `C 3 center`, then `R`. Mount each spool with its joint straight.
6. Tie the tendons (ratchet tension). Joints limp; straighten the finger by hand, then `Z` (or `C i zero` per joint). From now on `C i center` is refused for these joints.
7. **Direction**, one joint at a time: `M 1 100` (≈9° at the horn). The joint must **close**. If it does: `R`, `C 1 dir 1`. If it opens: `R`, `C 1 dir -1`. Repeat for 2 and 3 (`mcp_abd`: positive = toward the thumb). Until a joint has its direction confirmed, `J`/`P` refuse it.
8. **Scale** (optional now): `M i 400`, measure the joint angle, `R`, then `K i <400 / angle_in_rad>` (`K` only works while the joint is limp).
9. `C i limits` for each joint: the servo itself now refuses to pull past the joint's range (+4°).
10. `C save`. Power-cycle; `I` must say `cal=flash`.
11. Moves: `J 1 0.5`, `J 2 0.8`, `P` from Python (`RealHand(supply_budget=2500)`). Watch `F` (current, temperature) and `H`. Keep `R` ready, and a hand on the power switch.

For the other 13 servos later: steps 2–3 and 5–10 per servo. The 3 test servos stay IDs 1–3.

### Python (`software/tendra`)

`RealHand` auto-detects `v1-hls` and switches the watchdog on (`watchdog=(2.0, 3.0)` s; `None` = off; a long idle pause in a REPL relaxes the hand too): `set_targets`, `positions`, `feedback()` (with current and state), `set_torque_limit`, `set_supply_budget`, `set_watchdog`, `faults` / `clear_faults`, `health`, `calibration` / `save_calibration` / `load_calibration`, `zero_joint`, `set_direction`, `init_servo`, `write_servo_limits`, `center_servo`, `change_servo_id`. `FakeEsp32(hand="v1")` emulates this firmware for tests.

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

## Fingertip v3 (env `fingertip_v3`, STM32G031G8U6)

The small chip inside the sensing fingertip: scans the 8 × 11 touch grid, reads 4 Hall chips and the accelerometer, and sends about 300 frames a second at 2 Mbaud. Silent until asked: `S` start, `X` stop, `I` info, `R` reset the sensors, `BOOT` = ST's ROM bootloader.

```
pio run -e fingertip_v3
uv run python -m tendra.tip_update --port COM7 firmware/.pio/build/fingertip_v3/tip.bin   # from the repo root; don't press the pad
uv run python -m tendra.fingertip --port COM7                                                   # live view
```

**A closed tip can always be updated.** The first 2 KB of the chip hold a boot stub (`src/fingertip_stub/`) that updates never touch. At every power-up it listens 100 ms for the updater, then starts the firmware if its checksum is right; if not, it keeps listening. If a tip hangs: `--wait 30`, and switch its power off and on. `tip.bin` = stub + firmware + checksum (`tools/tip_image.py`); `firmware.bin` alone is refused. The stub's bytes are frozen in `src/fingertip_stub/stub.hex`: to change it, build `fingertip_v3_stub`, replace `stub.hex` with its `firmware.bin` as hex, test on an open board, and flash with `--replace-stub`. Tips with different stubs refuse each other's `tip.bin`, so don't change it without need.

**On the first open board, before any tip is glued shut:**

1. `I` must show `rom=53` or higher. **Below 53, never close that tip:** a low R3 row (a pressed pad, a short) would block every later update. The updater warns too.
2. `BOOT` → ROM → new firmware → `BOOT` again, without switching the power off in between.
3. Cut the power during the erase and during the writing, start it once with no PC attached, then update with `--wait 30`.
4. Update with the pad pressed. Then switch it on through the real cable and see that `found=1F` (the Hall chips want a fast supply ramp).
5. If the *very first* installation is interrupted, repeat it with `--replace-stub`: the last word written may be weak.
6. Read the option bytes and compare them with the factory values in the reference manual. PA14 is also the BOOT0 pin, so a changed boot selection could start the wrong program. Write-protecting page 0 is a later idea: try it on an open board only.

**Never add the independent watchdog (IWDG) to the tip firmware:** once started it can't be stopped, so it would reset the chip in the middle of an update.

Check without hardware, ~10 s (runs the real `tip.bin` in a chip emulator): `uv run --no-project --with unicorn python firmware/test/host/emulate_tip.py firmware/.pio/build/fingertip_v3/tip.bin`

Frame format: `src/fingertip/tip_frame.h`. Pins are tested against the board (`software/tests/test_fingertip.py`). `-DTIP_FAST=1` = 1 MHz sensor bus and 500 Hz, only after checking the signals on a scope. Not run on a real chip yet.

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
uvx --from ziglang python -m ziglang c++ -std=c++17 -O2 -Wall -Wextra -Isrc -Iinclude test/host/test_hls.cpp src/scs_bus.cpp src/hand_v1/hls_servo.cpp src/hand_v1/hand.cpp src/hand_v1/commands.cpp -o .pio/test_hls.exe && .pio/test_hls.exe
uvx --from ziglang python -m ziglang c++ -std=c++17 -O2 -w -Isrc/tactile test/host/test_tactile_frame.cpp -o .pio/test_tactile_frame.exe && .pio/test_tactile_frame.exe
```

`test_hls.cpp` runs the whole v1 firmware (except `main.cpp`) against a fake bus of HLS servos: the HLS register decoding, the ramp (speed and acceleration limits, no overshoot, no instant stop), the bus with and without echo, boot safety (the first packet is a broadcast torque-off; nothing moves for 0.5 s), torque-on without a jump, refusals (offline, multi-turn, outside the servo limits, `nan`/`inf`/extra values), faults (reset, error bits, heat, lost and back), the watchdog, the supply and current-budget supervisor, calibration in "flash" (CRC), servo setup (`init`, `limits`, `center`, ID change), the reply formats and the 100 Hz schedule.

## Sources and licenses

The Feetech bus and HLS code here is written from scratch (Apache-2.0, like the rest of the firmware). The protocol and register map were taken from Feetech's documentation and read (not copied) from the official [FTServo_Arduino](https://github.com/ftservo/FTServo_Arduino) library (`SCS.cpp`, `SCSCL.h/.cpp`). No third-party code is vendored.
