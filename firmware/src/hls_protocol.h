// Feetech HLS3606M register map and units (STS/HLS memory table, LITTLE-endian 16-bit registers).
//
// Packets and checksum are the shared Feetech format (scs_protocol.h). This file only knows what
// the registers mean. Sources: HLS3606M-C001 spec sheet (A/0, 2024-04-22), the Feetech STS memory
// table, and our own bench measurements of 2026-12-15 (firmware/CLAUDE.md, hls_test):
//   - torque value (goal torque, addr 44) ~ 6.5 mA per unit: current plateaued at ~520 mA with 80
//   - speed registers (goal 46, present 58) count 50 ticks/s per unit
//   - the servos ship with angle limits 0..0 = multi-turn; 0..4095 makes them single-turn
//
// Pure C++ with no Arduino dependencies, unit-tested on the PC (test/host/test_hls.cpp).
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "scs_protocol.h"

namespace hls {

// ----- Memory table -----
namespace reg {
constexpr uint8_t kModel = 3;          // 2 B, read-only
constexpr uint8_t kId = 5;             // EEPROM
constexpr uint8_t kBaud = 6;           // EEPROM, 0 = 1 Mbps
constexpr uint8_t kMinAngle = 9;       // EEPROM, 2 B (0..0 together with max = multi-turn)
constexpr uint8_t kMaxAngle = 11;      // EEPROM, 2 B
constexpr uint8_t kOffset = 31;        // EEPROM, 2 B, sign bit 11 (not used by the hand firmware)
constexpr uint8_t kMode = 33;          // EEPROM, 0 = position, 1 = speed (wheel), 2 = current
constexpr uint8_t kTorqueEnable = 40;  // 0 = off, 1 = on. NEVER write 128 (= "make here the centre")
constexpr uint8_t kAcc = 41;           // start of the goal block: acc, pos(2), torque(2), speed(2)
constexpr uint8_t kGoalPosition = 42;
constexpr uint8_t kGoalTorque = 44;    // in position mode: the current (torque) limit
constexpr uint8_t kGoalSpeed = 46;
constexpr uint8_t kLock = 55;          // 0 = EEPROM writable, 1 = locked
constexpr uint8_t kPresentPosition = 56;
constexpr uint8_t kPresentSpeed = 58;  // sign bit 15
constexpr uint8_t kPresentLoad = 60;   // sign bit 10, 0.1 % (really the drive/PWM level)
constexpr uint8_t kPresentVoltage = 62;  // 0.1 V
constexpr uint8_t kPresentTemp = 63;     // deg C
constexpr uint8_t kMoving = 66;
constexpr uint8_t kPresentCurrent = 69;  // 2 B, sign bit 15
}  // namespace reg

constexpr uint8_t kModePosition = 0;

// The goal block at kAcc: acc(1) position(2) torque(2) speed(2).
constexpr uint8_t kGoalBlockLen = 7;

// The state block the hand firmware reads every cycle: registers 40..70 in one READ, so one reply
// carries torque-enable (to spot a servo that reset), the goal it is holding and all feedback.
constexpr uint8_t kStateStart = reg::kTorqueEnable;
constexpr uint8_t kStateLen = 71 - kStateStart;  // 31 bytes

// ----- Units -----
constexpr int kTicksPerRev = 4096;
constexpr int kTicksMin = 0;
constexpr int kTicksMax = 4095;
constexpr int kTicksCenter = 2048;
constexpr float kTicksPerRad = kTicksPerRev / 6.283185307179586f;  // ~651.9
constexpr float kMaPerTorqueUnit = 6.5f;       // bench 2026-12-15
constexpr float kTicksPerSPerSpeedUnit = 50.0f;  // bench 2026-12-15
constexpr float kTicksPerS2PerAccUnit = 100.0f;  // Feetech STS docs (100 steps/s^2)
// Stall current at 5 V is ~1.1 A (spec sheet), i.e. ~170 torque units.
constexpr uint16_t kStallTorqueUnits = 170;

// Status error bits in a reply (STS family; any non-zero value is treated as a fault).
constexpr uint8_t kErrVoltage = 0x01;
constexpr uint8_t kErrSensor = 0x02;
constexpr uint8_t kErrOverheat = 0x04;
constexpr uint8_t kErrCurrent = 0x08;
constexpr uint8_t kErrOverload = 0x20;

inline uint16_t get16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
inline void put16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>(v >> 8);
}

// Decoded state block (registers 40..70).
struct State {
  bool torque_on = false;
  uint16_t goal = 0;          // ticks the servo is holding / moving to
  uint16_t torque_limit = 0;  // torque units
  int position = 0;           // ticks; can leave 0..4095 only in multi-turn mode
  int speed = 0;              // speed units (50 ticks/s), signed
  int load = 0;               // 0.1 %, signed
  float voltage = 0.0f;       // V
  int temperature = 0;        // deg C
  bool moving = false;
  float current_ma = 0.0f;    // signed
};

inline State decodeState(const uint8_t* d) {  // d = kStateLen bytes from kStateStart
  auto at = [d](uint8_t addr) { return d + (addr - kStateStart); };
  State s;
  s.torque_on = *at(reg::kTorqueEnable) != 0;
  s.goal = get16(at(reg::kGoalPosition));
  s.torque_limit = get16(at(reg::kGoalTorque));
  // Present position is sign-magnitude (bit 15) on STS-family servos; it can only go negative in
  // multi-turn mode, which the hand firmware refuses to move.
  s.position = scs::signMag(get16(at(reg::kPresentPosition)), 15);
  s.speed = scs::signMag(get16(at(reg::kPresentSpeed)), 15);
  s.load = scs::signMag(get16(at(reg::kPresentLoad)), 10);
  s.voltage = *at(reg::kPresentVoltage) * 0.1f;
  s.temperature = *at(reg::kPresentTemp);
  s.moving = *at(reg::kMoving) != 0;
  s.current_ma = scs::signMag(get16(at(reg::kPresentCurrent)), 15) * kMaPerTorqueUnit;
  return s;
}

// Goal block for one servo. `speed_units` must be >= 1 (0 means "no limit" to the servo).
inline void encodeGoal(uint8_t* out7, uint8_t acc_units, uint16_t ticks, uint16_t torque_units,
                       uint16_t speed_units) {
  if (speed_units < 1) speed_units = 1;
  if (ticks > kTicksMax) ticks = kTicksMax;
  out7[0] = acc_units;
  put16(out7 + 1, ticks);
  put16(out7 + 3, torque_units);
  put16(out7 + 5, speed_units);
}

inline uint16_t maToTorqueUnits(float ma) {
  if (!(ma > 0.0f)) return 0;  // also NaN
  const float u = ma / kMaPerTorqueUnit + 0.5f;
  return u > 1000.0f ? 1000 : static_cast<uint16_t>(u);
}
inline float torqueUnitsToMa(uint16_t u) { return u * kMaPerTorqueUnit; }

}  // namespace hls
