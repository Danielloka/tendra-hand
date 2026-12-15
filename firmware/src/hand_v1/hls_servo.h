// HlsServo: one V1 hand joint on a Feetech HLS3606M servo. Implements MotorDriver.
//
// The servo has its own position controller and a 12-bit absolute magnetic encoder, so there is
// no homing: it reports where it is. The firmware ramps the goal (ServoRamp, time-based) and the
// hand streams it to every servo in one SYNC WRITE (hand.cpp), together with the torque (current)
// limit, so joints move smoothly and together whatever the PC sends.
//
// A servo is only moved when it is "set up": position mode (0) with real angle limits
// (min < max). Factory servos are multi-turn (limits 0..0) and are refused until `C i init`.
//
// Safety:
//   - begin() switches torque OFF and only reads. Torque comes on with the first target, holding
//     the measured position first (fresh feedback required), so the joint never jumps.
//   - Goals are clamped to the joint range (calibrated) AND the servo's own angle limits.
//   - Faults latch and switch this servo off: a servo error bit (voltage, sensor, heat, current,
//     overload), temperature >= kTempFaultC, or a servo that turned its torque off by itself
//     (reset/brownout). One that stops answering while holding is marked LOST; when it answers
//     again it is switched off. Faults clear only with `E clear`; the joint then stays limp until
//     the next target.
//   - Above kTempDerateC the torque limit is lowered (derate()).
//
// Pure C++ (no Arduino), unit-tested on the PC against a fake servo bus (test/host/test_hls.cpp).
#pragma once

#include <stdint.h>

#include "config_v1.h"
#include "hls_protocol.h"
#include "motor_driver.h"
#include "scs_bus.h"
#include "servo_calibration.h"
#include "servo_ramp.h"

// Fault bits (latched per joint; the hand adds system faults, see hand.h).
namespace fault {
constexpr uint16_t kServoError = 1 << 0;  // the servo reported error bits (see servoErrorBits())
constexpr uint16_t kHot = 1 << 1;         // temperature >= kTempFaultC
constexpr uint16_t kReset = 1 << 2;       // torque went off by itself (servo reset / brownout)
constexpr uint16_t kLost = 1 << 3;        // stopped answering while holding
constexpr uint16_t kSupply = 1 << 4;      // released by the hand: supply voltage out of range
}  // namespace fault

// Bits of the per-joint state in F and E (not latched).
namespace jstate {
constexpr uint8_t kTorqueOn = 1 << 0;
constexpr uint8_t kFault = 1 << 1;
constexpr uint8_t kNotSetUp = 1 << 2;  // not mode 0 with real angle limits: `C i init`
constexpr uint8_t kDerated = 1 << 3;   // torque limit lowered for heat
constexpr uint8_t kOffline = 1 << 4;
constexpr uint8_t kNotCalibrated = 1 << 5;  // zero or direction never set: P/J refused (M, C i center ok)
}  // namespace jstate

// Per-joint calibration, the part kept in flash (cal_store.h).
struct JointCal {
  int16_t zero_ticks;
  bool invert;
  bool zero_set;        // true once calibrated (C i zero / Z), false = header default
  bool dir_set;         // true once the direction was confirmed (C i dir)
  float ticks_per_rad;  // servo ticks per JOINT radian
  float torque_ma;      // torque (current) limit
  float max_vel;        // rad/s (joint)
  float max_acc;        // rad/s^2 (joint)
};

class HlsServo : public MotorDriver {
 public:
  HlsServo(const ServoJointConfig& cfg, ScsBus& bus);

  // ----- MotorDriver -----
  void begin() override;
  void update(uint32_t now_us) override;
  void setTarget(float rad) override { trySetTarget(rad); }
  bool trySetTarget(float rad);  // false = refused (see notReadyReason())
  float target() const override;
  float position() const override;
  bool isMoving() const override { return torque_on_ && ramp_.isMoving(); }
  void setZero() override;
  void stop() override { ramp_.stop(); }
  void release() override;
  void setLimits(float max_vel_rad_s, float max_acc_rad_s2) override;  // ignored while moving
  void setScale(float ticks_per_rad) override { trySetScale(ticks_per_rad); }
  bool trySetScale(float ticks_per_rad);  // limp only; false = refused
  // Highest ramp acceleration [rad/s²] the servo's own backstop can follow at this scale.
  static float maxAccFor(float ticks_per_rad);
  float scale() const override { return cal_.ticks_per_rad; }
  void moveRaw(long ticks) override;
  bool online() const override { return seen_ && missed_ < kMaxMissedReplies; }
  bool feedback(MotorFeedback& out) const override;

  // ----- hand side -----
  const char* name() const { return cfg_.name; }
  uint8_t id() const { return cfg_.servo_id; }
  const ServoJointConfig& config() const { return cfg_; }

  // Reads the state block (blocking, ~0.5 ms when it answers). Detects faults, follows a limp joint.
  void poll(uint32_t now_ms);
  bool pollDue(uint32_t now_ms) const;
  // Reads mode and angle limits: is this servo a single-turn position servo?
  bool probe();
  void setNow(uint32_t now_ms) { now_ms_ = now_ms; }

  // Can it take raw moves (M, C i center)? (online, set up, no latched fault)
  bool ready() const { return online() && setup_ok_ && faults_ == 0; }
  // Can it take joint targets (P, J)? Also needs a zero and a confirmed direction.
  bool calibrated() const { return cal_.zero_set && cal_.dir_set; }
  bool readyForJoint() const { return ready() && calibrated(); }
  const char* notReadyReason() const;
  bool torqueOn() const { return torque_on_; }
  bool setUp() const { return setup_ok_; }
  uint16_t faults() const { return faults_; }
  uint8_t servoErrorBits() const { return servo_error_; }
  void addFault(uint16_t f);  // latches f and switches the servo off
  void clearFaults();
  uint8_t stateBits() const;

  // Torque limit after heat derating, in servo units (the hand may scale it down further).
  uint16_t derate() const;
  // Goal block for the hand's SYNC WRITE; only valid while torqueOn().
  void fillGoal(uint8_t* out7, uint16_t torque_units) const;
  // The hand's current torque cap for this joint (heat, budget, watchdog), used when torque comes on.
  void setTorqueCap(uint16_t units) { cap_units_ = units; }
  // Hold where the servo is now (goal = present position); used when the watchdog relax ends.
  void holdHere();
  // Servo-side acceleration backstop in servo units, at or above what the ramp may ask for.
  uint8_t accUnits() const;
  uint16_t goalTicks() const;

  // Measured state (valid when online()).
  const hls::State& state() const { return st_; }
  uint32_t feedbackAgeMs() const { return now_ms_ - last_ok_ms_; }

  // ----- calibration -----
  const JointCal& cal() const { return cal_; }
  void setCal(const JointCal& c);  // checked; torque must be off (refused otherwise)
  bool setTorqueMa(float ma);      // kMinTorqueMa..kMaxTorqueMa
  float torqueMa() const { return cal_.torque_ma; }
  // Joint range in servo ticks (lo <= hi), from the calibration, NOT clamped to the servo limits.
  void jointTickRange(long& lo, long& hi) const;
  int servoMinLimit() const { return servo_min_; }
  int servoMaxLimit() const { return servo_max_; }

  // ----- servo setup (EEPROM; torque is switched off first) -----
  bool initSingleTurn();       // mode 0, angle limits 0..4095
  bool writeJointLimits();     // angle limits = joint tick range + margin (needs a zero)
  bool moveToTicks(long ticks);  // raw ramped move inside the servo limits (C i center)
  bool setDirection(bool invert, bool confirmed);

 private:
  bool ensureTorque(bool joint_space);
  // Joint range in ticks widened by kServoLimitMarginTicks (where a calibrated joint can really be).
  void jointWindow(long& lo, long& hi) const;
  bool confirmTorqueOff();
  bool writeEepromLimits(int lo, int hi);
  void applyLimits();
  ServoCalibration calib() const { return {cal_.ticks_per_rad, cal_.zero_ticks, cal_.invert}; }
  long clampGoal(long t) const;

  const ServoJointConfig& cfg_;
  ScsBus& bus_;
  JointCal cal_;
  ServoRamp ramp_;  // absolute servo ticks
  hls::State st_;
  bool seen_ = false;        // answered at least once since boot or since it was lost
  uint8_t missed_ = 0;
  uint32_t now_ms_ = 0;
  uint32_t last_ok_ms_ = 0;
  uint32_t last_try_ms_ = 0;
  uint32_t last_us_ = 0;
  bool have_last_us_ = false;
  bool raw_ = false;          // the current target came from M / C i center: no joint-range clamp
  uint16_t cap_units_ = 0;    // 0 = not set yet
  bool torque_on_ = false;
  bool release_pending_ = false;  // torque-off write not acknowledged yet: retried on poll
  bool setup_ok_ = false;
  bool probed_ = false;
  int servo_min_ = 0, servo_max_ = 0;  // the servo's EEPROM angle limits
  uint8_t mode_ = 0xFF;
  uint16_t faults_ = 0;
  uint8_t servo_error_ = 0;
};
