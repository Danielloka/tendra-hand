#include "hls_servo.h"

#include <math.h>

namespace {
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace

HlsServo::HlsServo(const ServoJointConfig& cfg, ScsBus& bus) : cfg_(cfg), bus_(bus) {
  cal_.zero_ticks = cfg.zero_ticks;
  cal_.invert = cfg.invert;
  cal_.zero_set = false;
  cal_.dir_set = false;
  cal_.ticks_per_rad = cfg.servo_per_joint * hls::kTicksPerRad;
  cal_.torque_ma = kDefaultTorqueMa;
  cal_.max_vel = kDefaultMaxVelRad;
  cal_.max_acc = kDefaultAccRad;
  applyLimits();
  ramp_.reset(cfg.zero_ticks);
}

// ----- boot and polling -----

void HlsServo::begin() {
  // Never move on boot: torque explicitly off (the hand also broadcast it), then only read.
  bus_.writeByte(cfg_.servo_id, hls::reg::kTorqueEnable, 0);
  torque_on_ = false;
  poll(now_ms_);
}

bool HlsServo::pollDue(uint32_t now_ms) const {
  return online() || release_pending_ || now_ms - last_try_ms_ >= kOfflineRetryMs;
}

void HlsServo::poll(uint32_t now_ms) {
  now_ms_ = now_ms;
  last_try_ms_ = now_ms;
  if (release_pending_) {  // a torque-off write that was not acknowledged: keep trying
    if (bus_.writeByte(cfg_.servo_id, hls::reg::kTorqueEnable, 0)) release_pending_ = false;
  }
  uint8_t d[hls::kStateLen];
  if (!bus_.read(cfg_.servo_id, hls::kStateStart, d, hls::kStateLen)) {
    if (missed_ < 255) ++missed_;
    if (seen_ && missed_ >= kMaxMissedReplies) {
      // Lost. If it was holding, it may still hold its last goal on its own; we can't reach it.
      if (torque_on_) faults_ |= fault::kLost;
      torque_on_ = false;
      seen_ = false;  // answer again -> probed again, switched off
      probed_ = false;
    }
    return;
  }
  const bool reconnect = !seen_;
  missed_ = 0;
  seen_ = true;
  last_ok_ms_ = now_ms;
  st_ = hls::decodeState(d);
  servo_error_ = bus_.lastError();

  if (reconnect) {
    // First answer (boot, hot-plugged, or back after being lost): make sure it is limp and learn
    // how it is set up. A servo that was switched on by someone else is switched off.
    torque_on_ = false;
    if (st_.torque_on && !bus_.writeByte(cfg_.servo_id, hls::reg::kTorqueEnable, 0)) {
      release_pending_ = true;
    }
    probe();
  }

  if (torque_on_ && !st_.torque_on) addFault(fault::kReset);  // switched itself off
  if (servo_error_ != 0) addFault(fault::kServoError);
  if (st_.temperature >= kTempFaultC) addFault(fault::kHot);
  // Limp joint (moved by hand, by a tendon, ...): the ramp starts from where it really is.
  if (!torque_on_) ramp_.reset(static_cast<float>(st_.position));
}

bool HlsServo::probe() {
  probed_ = false;
  setup_ok_ = false;
  uint8_t lim[4] = {0, 0, 0, 0};
  uint8_t mode = 0xFF;
  if (!bus_.read(cfg_.servo_id, hls::reg::kMode, &mode, 1)) return false;
  if (!bus_.read(cfg_.servo_id, hls::reg::kMinAngle, lim, 4)) return false;
  mode_ = mode;
  servo_min_ = hls::get16(lim);
  servo_max_ = hls::get16(lim + 2);
  probed_ = true;
  setup_ok_ = mode_ == hls::kModePosition && servo_min_ < servo_max_ && servo_max_ <= hls::kTicksMax;
  return setup_ok_;
}

// ----- motion -----

void HlsServo::update(uint32_t now_us) {
  const float dt = have_last_us_ ? (now_us - last_us_) * 1e-6f : 0.0f;
  last_us_ = now_us;
  have_last_us_ = true;
  if (torque_on_) ramp_.update(dt);
}

long HlsServo::clampGoal(long t) const {
  return clampTicks(t, servo_min_, servo_max_);  // the servo's own limits (inside 0..4095)
}

void HlsServo::jointTickRange(long& lo, long& hi) const {
  const ServoCalibration c = calib();
  const long a = c.jointToTicks(cfg_.min_rad), b = c.jointToTicks(cfg_.max_rad);
  lo = a < b ? a : b;
  hi = a < b ? b : a;
}

void HlsServo::jointWindow(long& lo, long& hi) const {
  jointTickRange(lo, hi);
  lo -= kServoLimitMarginTicks;
  hi += kServoLimitMarginTicks;
}

uint16_t HlsServo::goalTicks() const {
  long t = clampGoal(lroundf(ramp_.position()));
  if (!raw_ && calibrated()) {
    // Joint-space moves never stream a goal outside the joint's range (+ margin), whatever the
    // ramp does (e.g. a lower acceleration set mid-move lengthens its braking distance).
    long lo, hi;
    jointWindow(lo, hi);
    t = clampTicks(t, lo, hi);
  }
  return static_cast<uint16_t>(t);
}

bool HlsServo::ensureTorque(bool joint_space) {
  if (torque_on_) return true;
  if (!ready()) return false;
  if (joint_space && !calibrated()) return false;
  // Position must be fresh and inside the servo's range, or switching on could jump.
  if (feedbackAgeMs() > kFeedbackMaxAgeMs) return false;
  // Outside the servo's own angle limits (pushed there by hand), holding "here" is impossible and
  // the servo would jump to its limit: refuse, the joint must be moved back first.
  if (st_.position < servo_min_ || st_.position > servo_max_) return false;
  // A joint-space move also needs the joint where its calibration says it can be: otherwise the
  // zero is wrong (or the horn crossed the 0/4095 seam) and "q" means something else.
  if (joint_space) {
    long lo, hi;
    jointWindow(lo, hi);
    if (st_.position < lo || st_.position > hi) return false;
  }
  ramp_.reset(static_cast<float>(st_.position));
  raw_ = !joint_space;
  uint8_t g[hls::kGoalBlockLen];
  // Hold exactly where it is, with the hand's current torque cap, before torque comes on.
  const uint16_t units = cap_units_ && cap_units_ < derate() ? cap_units_ : derate();
  fillGoal(g, units);
  if (!bus_.write(cfg_.servo_id, hls::reg::kAcc, g, hls::kGoalBlockLen)) return false;
  if (!bus_.writeByte(cfg_.servo_id, hls::reg::kTorqueEnable, 1)) {
    bus_.writeByte(cfg_.servo_id, hls::reg::kTorqueEnable, 0);  // it may have landed anyway
    return false;
  }
  torque_on_ = true;
  st_.torque_on = true;  // so the next poll does not mistake the old reading for a reset
  return true;
}

bool HlsServo::trySetTarget(float rad) {
  if (!isfinite(rad)) return false;
  rad = clampf(rad, cfg_.min_rad, cfg_.max_rad);
  if (!calibrated() || !ensureTorque(true)) return false;
  // From raw mode back to joint space: only if the joint is inside its window, else stay put.
  if (raw_) {
    long wl, wh;
    jointWindow(wl, wh);
    const long here = lroundf(ramp_.position());
    if (here < wl || here > wh) return false;
    raw_ = false;
  }
  long lo, hi;
  jointTickRange(lo, hi);
  const long t = clampTicks(calib().jointToTicks(rad), lo, hi);
  ramp_.setTarget(static_cast<float>(clampGoal(t)));
  return true;
}

float HlsServo::target() const { return calib().ticksToJoint(lroundf(ramp_.target())); }

float HlsServo::position() const {
  return calib().ticksToJoint(online() ? st_.position : lroundf(ramp_.position()));
}

void HlsServo::moveRaw(long ticks) {
  if (ticks > kMaxRawMove) ticks = kMaxRawMove;
  if (ticks < -kMaxRawMove) ticks = -kMaxRawMove;
  if (!ensureTorque(false)) return;
  raw_ = true;
  const long t = lroundf(ramp_.target()) + (cal_.invert ? -ticks : ticks);  // positive = closing
  ramp_.setTarget(static_cast<float>(clampGoal(t)));
}

bool HlsServo::moveToTicks(long ticks) {
  if (!ensureTorque(false)) return false;
  raw_ = true;
  ramp_.setTarget(static_cast<float>(clampGoal(ticks)));
  return true;
}

void HlsServo::release() {
  if (!bus_.writeByte(cfg_.servo_id, hls::reg::kTorqueEnable, 0)) release_pending_ = online();
  torque_on_ = false;
  raw_ = false;
  ramp_.reset(online() ? static_cast<float>(st_.position) : ramp_.position());
}

void HlsServo::holdHere() {
  if (torque_on_ && online()) ramp_.reset(static_cast<float>(st_.position));
}

uint8_t HlsServo::accUnits() const {
  // 20 % above the ramp's own acceleration, so the servo can always follow the stream.
  const float a = 1.2f * cal_.max_acc * cal_.ticks_per_rad / hls::kTicksPerS2PerAccUnit + 1.0f;
  if (a <= kServoAccUnits) return kServoAccUnits;
  return a >= 254.0f ? 254 : static_cast<uint8_t>(a);
}

void HlsServo::addFault(uint16_t f) {
  faults_ |= f;
  if (torque_on_ || st_.torque_on) release();
}

void HlsServo::clearFaults() {
  faults_ = 0;
  servo_error_ = 0;
}

const char* HlsServo::notReadyReason() const {
  if (!online()) return "offline";
  if (faults_) return "fault (E)";
  if (!setup_ok_) return probed_ ? "not set up (C i init)" : "not probed";
  if (!torque_on_) {
    if (st_.position < servo_min_ || st_.position > servo_max_)
      return "outside the servo limits (move it back by hand)";
    if (feedbackAgeMs() > kFeedbackMaxAgeMs) return "no fresh feedback";
  }
  if (!cal_.zero_set) return "not calibrated (C i zero)";
  if (!cal_.dir_set) return "direction not confirmed (C i dir 1|-1)";
  if (!torque_on_) {
    long lo, hi;
    jointWindow(lo, hi);
    if (st_.position < lo || st_.position > hi)
      return "outside its calibrated range (zero wrong? move it back, or C i zero)";
  }
  if (raw_) return "after a raw move it is outside its range (R, move it back)";
  return "could not switch on (bus error?)";
}

uint8_t HlsServo::stateBits() const {
  uint8_t b = 0;
  if (torque_on_) b |= jstate::kTorqueOn;
  if (faults_) b |= jstate::kFault;
  if (!setup_ok_) b |= jstate::kNotSetUp;
  if (online() && st_.temperature >= kTempDerateC) b |= jstate::kDerated;
  if (!online()) b |= jstate::kOffline;
  if (!calibrated()) b |= jstate::kNotCalibrated;
  return b;
}

uint16_t HlsServo::derate() const {
  float k = 1.0f;
  if (online() && st_.temperature > kTempDerateC) {
    const float x = static_cast<float>(st_.temperature - kTempDerateC) / (kTempDerateEndC - kTempDerateC);
    k = 1.0f - (1.0f - kTempDerateFloor) * clampf(x, 0.0f, 1.0f);
  }
  return hls::maToTorqueUnits(cal_.torque_ma * k);
}

void HlsServo::fillGoal(uint8_t* out7, uint16_t torque_units) const {
  // Servo-side speed backstop a bit above the ramp's own cruise speed (never 0 = unlimited).
  float v = cal_.max_vel * cal_.ticks_per_rad * kServoSpeedMargin;
  if (v > kServoMaxTicksPerS * kServoSpeedMargin) v = kServoMaxTicksPerS * kServoSpeedMargin;
  const uint16_t speed = static_cast<uint16_t>(v / hls::kTicksPerSPerSpeedUnit + 1.0f);
  hls::encodeGoal(out7, accUnits(), goalTicks(), torque_units, speed);
}

bool HlsServo::feedback(MotorFeedback& out) const {
  if (!online()) return false;
  out.position_rad = calib().ticksToJoint(st_.position);
  out.load_pct = calib().sign() * st_.load * 0.1f;  // positive = pulling in the closing direction
  out.temperature_c = static_cast<float>(st_.temperature);
  out.voltage_v = st_.voltage;
  out.error = servo_error_;
  return true;
}

// ----- calibration -----

void HlsServo::applyLimits() {
  float v = cal_.max_vel * cal_.ticks_per_rad;
  if (v > kServoMaxTicksPerS) v = kServoMaxTicksPerS;
  ramp_.configure(v, cal_.max_acc * cal_.ticks_per_rad);
}

void HlsServo::setLimits(float max_vel_rad_s, float max_acc_rad_s2) {
  // A lower acceleration mid-move would lengthen the braking distance past the target.
  if (isMoving()) return;
  if (!(max_vel_rad_s > 0.0f) || !(max_acc_rad_s2 > 0.0f)) return;  // also NaN
  cal_.max_vel = clampf(max_vel_rad_s, 0.01f, kMaxVelRad);
  cal_.max_acc = clampf(max_acc_rad_s2, 0.01f, maxAccFor(cal_.ticks_per_rad));
  applyLimits();
}

float HlsServo::maxAccFor(float ticks_per_rad) {
  // The servo's own acceleration backstop (254 units, 1.2 x the ramp's) must cover the ramp.
  const float servo = 254.0f * hls::kTicksPerS2PerAccUnit / (1.2f * ticks_per_rad);
  return servo < kMaxAccRad ? servo : kMaxAccRad;
}

bool HlsServo::trySetScale(float ticks_per_rad) {
  // Limp only: the joint window (goal clamp) and the ramp's tick acceleration depend on it.
  if (torque_on_) return false;
  if (!(ticks_per_rad >= 100.0f && ticks_per_rad <= 5000.0f)) return false;
  cal_.ticks_per_rad = ticks_per_rad;
  const float a = maxAccFor(ticks_per_rad);
  if (cal_.max_acc > a) cal_.max_acc = a;
  applyLimits();
  return true;
}

void HlsServo::setZero() {
  if (torque_on_ || !online()) return;
  cal_.zero_ticks = static_cast<int16_t>(st_.position);
  cal_.zero_set = true;
}

bool HlsServo::setDirection(bool invert, bool confirmed) {
  if (torque_on_) return false;
  cal_.invert = invert;
  cal_.dir_set = confirmed;
  return true;
}

bool HlsServo::setTorqueMa(float ma) {
  if (!(ma >= kMinTorqueMa && ma <= kMaxTorqueMa)) return false;
  cal_.torque_ma = ma;
  return true;
}

void HlsServo::setCal(const JointCal& c) {
  if (torque_on_) return;
  if (c.zero_ticks >= hls::kTicksMin && c.zero_ticks <= hls::kTicksMax) {
    cal_.zero_ticks = c.zero_ticks;
    cal_.zero_set = c.zero_set;
  }
  cal_.invert = c.invert;
  cal_.dir_set = c.dir_set;
  if (c.ticks_per_rad >= 100.0f && c.ticks_per_rad <= 5000.0f) cal_.ticks_per_rad = c.ticks_per_rad;
  setTorqueMa(c.torque_ma);  // ignored when out of range
  setLimits(c.max_vel, c.max_acc);
  applyLimits();
}

// ----- servo setup (EEPROM) -----

bool HlsServo::confirmTorqueOff() {
  for (int k = 0; k < 3; ++k) {
    uint8_t en = 1;
    if (bus_.writeByte(cfg_.servo_id, hls::reg::kTorqueEnable, 0) &&
        bus_.read(cfg_.servo_id, hls::reg::kTorqueEnable, &en, 1) && en == 0) {
      torque_on_ = false;
      return true;
    }
  }
  return false;
}

bool HlsServo::writeEepromLimits(int lo, int hi) {
  if (lo < hls::kTicksMin || hi > hls::kTicksMax || lo >= hi) return false;
  if (!online() || !confirmTorqueOff()) return false;
  uint8_t d[4];
  hls::put16(d, static_cast<uint16_t>(lo));
  hls::put16(d + 2, static_cast<uint16_t>(hi));
  // Once an unlock was sent, every exit path locks again (even if the unlock's ack was lost).
  bool ok = bus_.writeByte(cfg_.servo_id, hls::reg::kLock, 0);
  ok = ok && bus_.writeByte(cfg_.servo_id, hls::reg::kMode, hls::kModePosition);
  ok = ok && bus_.write(cfg_.servo_id, hls::reg::kMinAngle, d, 4);
  bus_.pause(20000);                                  // EEPROM write time
  bus_.writeByte(cfg_.servo_id, hls::reg::kLock, 1);  // always lock again
  if (!ok) return false;
  probe();
  return setup_ok_ && servo_min_ == lo && servo_max_ == hi;
}

bool HlsServo::initSingleTurn() { return writeEepromLimits(hls::kTicksMin, hls::kTicksMax); }

bool HlsServo::writeJointLimits() {
  if (!cal_.zero_set) return false;
  long lo, hi;
  jointTickRange(lo, hi);
  lo -= kServoLimitMarginTicks;
  hi += kServoLimitMarginTicks;
  if (lo < hls::kTicksMin || hi > hls::kTicksMax) return false;  // range crosses the seam
  return writeEepromLimits(static_cast<int>(lo), static_cast<int>(hi));
}
