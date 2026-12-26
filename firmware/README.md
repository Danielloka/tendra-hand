# Firmware

Firmware for the **ESP32-S3-N16R8** and the fingertip's own chip, built with **PlatformIO** (C++17).

**The hand's motor firmware is being rebuilt** for the real hand (Fusion "Tendra Hand - full hand"). The older versions (V0 steppers, `hand_v1` servos, finger test, tactile bench) are in [`archive/firmware/`](../archive/firmware/).

| Build env | What | Source |
|---|---|---|
| `hls_test` (default) | test bench: a few Feetech HLS3606M servos, by hand | `src/hls_test/` |
| `wire_test` | bending test for the finger wires, up to 3 micro servos | `src/wire_test/` |
| `fingertip_v3` | the **STM32G031** inside fingertip v3, no motors | `src/fingertip/` |
| `fingertip_v3_stub` | its 2 KB boot stub | `src/fingertip_stub/` |

Shared bus code for the rebuild: `src/scs_protocol.h`, `src/scs_bus.*`, `src/scs_uart_port.h` (Feetech packets, UART) and `src/hls_protocol.h` (HLS3606M registers and measured units).

## Build, flash, talk to it

From this folder:

```bash
pio run -e hls_test              # build
pio run -e hls_test -t upload    # flash (ESP32 on USB-C)
pio device monitor               # type commands, see replies (Ctrl+C to quit)
```

If the upload can't connect: hold **BOOT**, tap **RESET**, release BOOT, and try again. Only one program can hold the COM port.

**Safety:** nothing moves before a command, motor outputs are off first in `setup()`, and PSRAM stays disabled (GPIO 35-37).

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

## Host tests

`test/host/test_tip_frame.cpp` and `emulate_tip.py` test the fingertip firmware on the PC; the run commands are in their headers.

## Sources and licenses

The Feetech bus and HLS code here is written from scratch (Apache-2.0, like the rest of the firmware). The protocol and register map were taken from Feetech's documentation and read (not copied) from the official [FTServo_Arduino](https://github.com/ftservo/FTServo_Arduino) library (`SCS.cpp`, `SCSCL.h/.cpp`). No third-party code is vendored.
