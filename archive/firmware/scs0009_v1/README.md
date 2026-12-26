# Archive: V1 hand firmware for Feetech SCS0009 servos (0.4.0)

Archived 2026-12-15, when the V1 hand moved to Feetech **HLS3606M** servos (firmware 0.5.0, variant `v1-hls`).
This folder is **not built** (PlatformIO only compiles `firmware/src/`). It is kept for reference.

What's here (a snapshot of the files as they were in 0.4.0):

| File | What it was |
|---|---|
| `src/main.cpp` | the shared v0/v1 main (the `TENDRA_HAND_V1` branches are the SCS0009 hand) |
| `src/scs0009_servo.{h,cpp}` | `Scs0009Servo`, the `MotorDriver` for one SCS0009 joint |
| `src/scs_protocol.h`, `src/scs_bus.{h,cpp}` | the SCS bus with the SCS0009 (big-endian) register map |
| `src/servo_calibration.h` | joint angle ↔ servo ticks |
| `include/config_v1.h` | 16 joints, SCS0009 units (1024 ticks over 300°) |
| `test/test_scs.cpp` | its PC unit tests |

The exact repo state is also saved as the git tag **`fw-scs0009-v1-0.4.0`**:
`git checkout fw-scs0009-v1-0.4.0 -- firmware/` brings it back.

SCS0009 facts worth keeping: 10-bit position (0..1023 over 300°, centre 512), big-endian registers, goal block at
42 (position, time, speed), feedback at 56..63, 1 Mbps. Backs off by itself after 2 s above 80 % load.
