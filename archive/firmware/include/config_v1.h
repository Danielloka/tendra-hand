// Tendra Hand V1 configuration: 16 Feetech HLS3606M servos (half-duplex TTL bus via the FE-URT
// board) for 20 joints: the four finger DIPs are coupled passively to their PIPs, so the firmware
// never sees them. Used only by the `hand_v1_servo` build (src/hand_v1/). The v0 stepper hand uses
// config.h; the old SCS0009 version of this file is in firmware/archive/scs0009_v1/.
//
// Keep in sync with the PC side (tendra.joints.V1, checked by tests) and the v1 sim model.
//
// Everything here is a DEFAULT: per-joint calibration (zero, direction, scale, torque limit) is
// stored in the ESP32's flash (`C save`) and overrides these values at boot.
#pragma once

#include <stdint.h>

#define FIRMWARE_VERSION "0.5.0"  // 0.5.0: HLS3606M servos (was SCS0009 in 0.4.x)
#define HAND_VARIANT "v1-hls"
#define PROTOCOL_VERSION 2         // 2: adds T C W E H G N and current/state in F

constexpr int kNumJoints = 16;
constexpr float kDegToRad = 0.017453292519943295f;

// ----- Servo bus (ESP32-S3 UART1 -> FE-URT -> servos) -----
// GPIO 17/18 are plain GPIOs on the ESP32-S3-N16R8: not strapping pins (0, 3, 45, 46), not
// USB (19, 20), not UART0 (43, 44), not flash/PSRAM (26-37), not the RGB LED (48).
// Wiring: ESP32 TX (GPIO 17) -> URT "TX", ESP32 RX (GPIO 18) -> URT "RX", GND to GND (same as the
// hls_test bench). Servo power goes into the URT/splitters, never through the ESP32.
constexpr int kServoUartTxPin = 17;
constexpr int kServoUartRxPin = 18;
constexpr uint32_t kServoBaud = 1000000;      // HLS3606M factory default
constexpr uint32_t kServoReplyTimeoutUs = 2500;

// ----- Bus schedule -----
// Goals of every holding servo go out in one SYNC WRITE this often; in between, one servo's state
// block (31 bytes, ~0.5 ms) is read per loop, round robin, so 16 servos refresh about every 10 ms.
constexpr uint32_t kGoalPeriodUs = 10000;     // 100 Hz
constexpr uint32_t kOfflineRetryMs = 500;     // an offline servo is only pinged this often
constexpr uint8_t kMaxMissedReplies = 3;      // timeouts in a row before a servo counts as offline
constexpr uint32_t kFeedbackMaxAgeMs = 100;   // torque only comes on with feedback younger than this

// ----- Motion (joint space, then converted to servo ticks per joint) -----
constexpr float kDefaultMaxVelRad = 1.5f;     // rad/s (joint)
constexpr float kDefaultAccRad = 6.0f;        // rad/s^2 (joint)
constexpr float kMaxVelRad = 8.0f;            // V refuses more
constexpr float kMaxAccRad = 60.0f;
// Hard cap of the firmware's ramp at the servo horn: ~264 deg/s (the HLS does ~545 deg/s at 5 V).
constexpr float kServoMaxTicksPerS = 3000.0f;
// Servo-side backstops sent with every goal: speed (50 ticks/s per unit) a bit above the ramp's,
// acceleration 100 x 100 ticks/s^2. They only matter if a goal ever jumps (they never should).
constexpr float kServoSpeedMargin = 1.5f;
constexpr uint8_t kServoAccUnits = 100;      // minimum; raised per joint to 1.2 x the ramp's
// Largest raw move (M) per command, servo ticks (~90 deg at the horn).
constexpr long kMaxRawMove = 1024;
// Margin added around the joint's tick range when `C i limits` writes the servo's own angle limits.
constexpr int kServoLimitMarginTicks = 46;    // ~4 deg at the horn

// ----- Torque (current) limits -----
// Sent in every goal block (HLS register 44, ~6.5 mA per unit). Stall is ~1.1 A at 5 V. With the
// 5 mm spool and 0.4 mm line the hardware notes cap the HLS at ~75 % of stall (tendon force).
constexpr float kDefaultTorqueMa = 500.0f;    // ~45 % of stall: moves a finger, gentle on tendons
// T refuses more. ~65 % of stall by the 6.5 mA/unit estimate, leaving margin under the tendon's
// ~75 % cap: that unit is only confirmed against the servo's own current reading, and the bench saw
// ~15 % more current than the limit. Raise to ~830 after an ammeter check at stall.
constexpr float kMaxTorqueMa = 720.0f;
constexpr float kMinTorqueMa = 30.0f;
// Watchdog "relax" level: what a joint may still pull with after the PC went quiet.
constexpr float kRelaxTorqueMa = 150.0f;

// ----- Supervisor -----
constexpr float kDefaultSupplyBudgetMa = 2500.0f;  // bench: 5 V / 3 A adapter. Raise with G.
constexpr float kMaxSupplyBudgetMa = 30000.0f;
constexpr float kSupplyLowV = 4.5f;           // below this (median of servos) for kSupplyLowMs:
constexpr uint32_t kSupplyLowMs = 300;        //   every servo off (fault SUPPLY)
constexpr int kTempDerateC = 60;              // torque limit falls linearly from 100 % here ...
constexpr int kTempDerateEndC = 70;           // ... to 40 % here
constexpr float kTempDerateFloor = 0.4f;
constexpr int kTempFaultC = 75;               // this servo off (fault HOT); the HLS cuts at 80

// Spool radius on the servo horn (m), the same on every hand servo. Informational: the scale that
// matters is servo_per_joint = r_joint_drum / r_spool.
constexpr float kDefaultSpoolRadius = 0.005f;  // 5 mm (2026-12-10)

struct ServoJointConfig {
  const char* name;
  uint8_t servo_id;       // bus ID = motor number
  float min_rad;          // joint limits, positive = closing the hand
  float max_rad;
  bool invert;            // true if increasing servo ticks opens the joint (default; calibrate)
  float spool_radius_m;
  float servo_per_joint;  // servo radians per joint radian (drum / spool)
  int16_t zero_ticks;     // default servo reading with the joint straight (q = 0); calibrate
};

// Motor order M1..M16 = protocol order = servo ID. The four finger DIPs have no servo: a rigid
// linkage bar bends each DIP by ~0.75 x its PIP (hardware/cad/dip_linkage.py).
// servo_per_joint = drum radius / 5 mm spool: thumb_cmc_rot 7 mm -> 1.4, every other drum
// 6 mm -> 1.2. Limits: the bending joints have hard stops ~1.5 deg below 0 and just above 90 deg
// (measured on the Fusion design "Tendra Hand - full hand", hardware/cad/full_hand.py; thumb_ip assumed).
// zero_ticks 2048 = the horn's centre: mount each spool with the servo at its centre (`C i center`)
// and the joint straight, so the whole range stays far from the 0/4095 seam. The widest range,
// thumb_cmc_rot, needs 140 deg x 1.4 = 196 servo degrees (2230 ticks): it fits around 2048.
// Wrist (servos 17/18, multi-turn, lead-screw drive) comes later: it needs multi-turn support.
constexpr ServoJointConfig kJoints[kNumJoints] = {
    {"index_pip",       1,  0 * kDegToRad,   90 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"index_mcp_flex",  2,  0 * kDegToRad,   90 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"index_mcp_abd",   3, -15 * kDegToRad,  15 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"thumb_ip",        4,  0 * kDegToRad,   90 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"thumb_mcp_flex",  5,  0 * kDegToRad,   90 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"thumb_cmc_flex",  6,  0 * kDegToRad,   90 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"thumb_cmc_rot",   7, -100 * kDegToRad, 40 * kDegToRad, false, kDefaultSpoolRadius, 1.4f, 2048},  // 7 mm drum
    {"middle_pip",      8,  0 * kDegToRad,   90 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"middle_mcp_flex", 9,  0 * kDegToRad,   90 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"middle_mcp_abd", 10, -15 * kDegToRad,  15 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"ring_pip",       11,  0 * kDegToRad,   90 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"ring_mcp_flex",  12,  0 * kDegToRad,   90 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"ring_mcp_abd",   13, -15 * kDegToRad,  15 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"little_pip",     14,  0 * kDegToRad,   90 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"little_mcp_flex",15,  0 * kDegToRad,   90 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
    {"little_mcp_abd", 16, -20 * kDegToRad,  20 * kDegToRad, false, kDefaultSpoolRadius, 1.2f, 2048},
};
// mcp_abd: positive = toward the thumb, for every finger.
