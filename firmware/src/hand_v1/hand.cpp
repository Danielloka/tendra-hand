#include "hand.h"

#include <string.h>

HlsHand::HlsHand(ScsBus& bus) : bus_(bus) {
  for (int i = 0; i < kNumJoints; ++i) joints_[i] = new HlsServo(kJoints[i], bus_);
}

HlsHand::~HlsHand() {
  for (HlsServo* j : joints_) delete j;
}

void HlsHand::begin(uint32_t now_us, uint32_t now_ms) {
  // Safety first: every servo torque OFF (broadcast reaches even unknown IDs; it has no reply, so
  // send it 3 times: one corrupted packet must not leave a servo on). Then each joint switches its
  // own servo off again (acknowledged) and reads where it is. Nothing moves.
  for (int k = 0; k < 3; ++k) {
    bus_.writeByte(scs::kBroadcastId, hls::reg::kTorqueEnable, 0);
    bus_.pause(3000);
  }
  for (HlsServo* j : joints_) {
    j->setNow(now_ms);
    j->begin();
  }
  last_goal_us_ = now_us;
  last_step_us_ = now_us;
  last_feed_ms_ = now_ms;
  started_ = true;
}

int HlsHand::indexOfId(uint8_t id) const {
  for (int i = 0; i < kNumJoints; ++i) {
    if (joints_[i]->id() == id) return i;
  }
  return -1;
}

void HlsHand::step(uint32_t now_us, uint32_t now_ms) {
  const uint32_t gap = now_us - last_step_us_;
  if (started_ && gap > health_.loop_max_us) health_.loop_max_us = gap;
  last_step_us_ = now_us;
  for (HlsServo* j : joints_) {
    j->setNow(now_ms);
    j->update(now_us);
  }
  if (now_us - last_goal_us_ >= kGoalPeriodUs) {
    last_goal_us_ = now_us;
    supervise(now_ms);
    for (int i = 0; i < kNumJoints; ++i) joints_[i]->setTorqueCap(effectiveTorque(i));
    sendGoals();
  } else {
    pollNext(now_ms);
  }
}

void HlsHand::sendGoals() {
  uint8_t ids[kNumJoints];
  uint8_t data[kNumJoints * hls::kGoalBlockLen];
  size_t n = 0;
  for (int i = 0; i < kNumJoints; ++i) {
    const HlsServo& j = *joints_[i];
    if (!j.torqueOn()) continue;
    ids[n] = j.id();
    j.fillGoal(data + n * hls::kGoalBlockLen, effectiveTorque(i));
    ++n;
  }
  // Every holding joint, every period: a lost broadcast packet is repaired 10 ms later, and
  // torque-limit changes (heat, budget, watchdog) take effect within one period.
  if (n > 0 && bus_.syncWrite(hls::reg::kAcc, hls::kGoalBlockLen, ids, data, n)) ++health_.goal_frames;
}

void HlsHand::pollNext(uint32_t now_ms) {
  for (int k = 0; k < kNumJoints; ++k) {
    HlsServo* j = joints_[poll_next_];
    poll_next_ = (poll_next_ + 1) % kNumJoints;
    if (j->pollDue(now_ms)) {
      j->poll(now_ms);
      ++health_.polls;
      return;
    }
  }
}

uint16_t HlsHand::effectiveTorque(int i) const {
  float u = joints_[i]->derate() * health_.budget_scale;
  if (relaxed_) {
    const float relax = hls::maToTorqueUnits(kRelaxTorqueMa);
    if (u > relax) u = relax;
  }
  return u < 1.0f ? 1 : static_cast<uint16_t>(u);
}

void HlsHand::supervise(uint32_t now_ms) {
  // ----- watchdog -----
  if (wd_timeout_ms_ > 0) {
    const uint32_t quiet = now_ms - last_feed_ms_;
    if (relaxed_) {
      link_ = LinkState::kRelax;  // until a motion command (wake)
    } else if (quiet > wd_timeout_ms_ + wd_hold_ms_) {
      stopAll();  // once, on entering relax
      relaxed_ = true;
      link_ = LinkState::kRelax;
    } else if (quiet > wd_timeout_ms_) {
      link_ = LinkState::kHold;
    } else {
      link_ = LinkState::kOk;
    }
  } else {
    link_ = LinkState::kOff;
  }

  // ----- supply voltage (median of the servos that answer) and total current -----
  float v[kNumJoints];
  int n = 0;
  float total = 0.0f;
  for (const HlsServo* j : joints_) {
    if (!j->online()) continue;
    const float volts = j->state().voltage;
    if (volts > 1.0f) {
      // insertion sort, n <= 16
      int k = n++;
      while (k > 0 && v[k - 1] > volts) {
        v[k] = v[k - 1];
        --k;
      }
      v[k] = volts;
    }
    total += j->state().current_ma < 0 ? -j->state().current_ma : j->state().current_ma;
  }
  health_.current_total_ma = total;
  health_.v_median = n ? v[n / 2] : 0.0f;

  // Only while something holds: a limp hand on a supply that is still ramping up is no fault.
  if (n > 0 && anyTorqueOn()) {
    uint16_t f = 0;
    if (health_.v_median > kSupplyHighV) {
      f = sysfault::kSupplyHigh;
    } else if (health_.v_median < kSupplyLowV) {
      if (!low_) {
        low_ = true;
        low_since_ms_ = now_ms;
      } else if (now_ms - low_since_ms_ >= kSupplyLowMs) {
        f = sysfault::kSupplyLow;
      }
    } else {
      low_ = false;
    }
    if (f) {
      sys_faults_ |= f;
      for (HlsServo* j : joints_) {
        if (j->online()) j->addFault(fault::kSupply);
      }
      bus_.writeByte(scs::kBroadcastId, hls::reg::kTorqueEnable, 0);
    }
  } else {
    low_ = false;
  }

  // ----- current budget: scale every torque limit down together, recover slowly (~1 s) -----
  if (total > budget_ma_) {
    health_.budget_scale *= 0.9f;
    if (health_.budget_scale < 0.2f) health_.budget_scale = 0.2f;
  } else if (total < 0.8f * budget_ma_ && health_.budget_scale < 1.0f) {
    health_.budget_scale += 0.01f;
    if (health_.budget_scale > 1.0f) health_.budget_scale = 1.0f;
  }
}

void HlsHand::feed(uint32_t now_ms) {
  last_feed_ms_ = now_ms;
  if (link_ == LinkState::kHold) link_ = LinkState::kOk;
}

void HlsHand::wake() {
  if (!relaxed_) return;
  for (HlsServo* j : joints_) j->holdHere();  // no snap back to the goal held before the relax
  relaxed_ = false;
  link_ = wd_timeout_ms_ ? LinkState::kOk : LinkState::kOff;
}

void HlsHand::setWatchdog(uint32_t timeout_ms, uint32_t hold_ms, uint32_t now_ms) {
  wd_timeout_ms_ = timeout_ms;
  wd_hold_ms_ = hold_ms;
  last_feed_ms_ = now_ms;
  if (!relaxed_) link_ = timeout_ms ? LinkState::kOk : LinkState::kOff;
  if (!timeout_ms) wake();  // turning it off ends a relax too (re-anchored first)
}

void HlsHand::releaseAll() {
  // Broadcast first (reaches every servo at once, even unknown IDs), then each joint (acknowledged).
  for (int k = 0; k < 2; ++k) bus_.writeByte(scs::kBroadcastId, hls::reg::kTorqueEnable, 0);
  for (HlsServo* j : joints_) j->release();
}

void HlsHand::stopAll() {
  for (HlsServo* j : joints_) j->stop();
}

bool HlsHand::anyTorqueOn() const {
  for (const HlsServo* j : joints_) {
    if (j->torqueOn()) return true;
  }
  return false;
}

bool HlsHand::anyMoving() const {
  for (const HlsServo* j : joints_) {
    if (j->isMoving()) return true;
  }
  return false;
}

void HlsHand::clearFaults() {
  sys_faults_ = 0;
  low_ = false;
  for (HlsServo* j : joints_) j->clearFaults();
}

bool HlsHand::setSupplyBudget(float ma) {
  if (!(ma >= 500.0f && ma <= kMaxSupplyBudgetMa)) return false;
  budget_ma_ = ma;
  return true;
}

// ----- calibration -----

void HlsHand::exportCal(StoredCal& out) const {
  memset(&out, 0, sizeof(out));  // padding too: the CRC covers raw bytes
  for (int i = 0; i < kNumJoints; ++i) {
    const JointCal& c = joints_[i]->cal();
    StoredJoint& s = out.joints[i];
    s.zero_ticks = c.zero_ticks;
    s.invert = c.invert ? 1 : 0;
    s.zero_set = c.zero_set ? 1 : 0;
    s.dir_set = c.dir_set ? 1 : 0;
    s.ticks_per_rad = c.ticks_per_rad;
    s.torque_ma = c.torque_ma;
    s.max_vel = c.max_vel;
    s.max_acc = c.max_acc;
  }
  sealCal(out);
}

bool HlsHand::importCal(const StoredCal& in) {
  if (!calValid(in) || anyTorqueOn()) return false;
  for (int i = 0; i < kNumJoints; ++i) {
    const StoredJoint& s = in.joints[i];
    JointCal c = joints_[i]->cal();
    c.zero_ticks = s.zero_ticks;
    c.invert = s.invert != 0;
    c.zero_set = s.zero_set != 0;
    c.dir_set = s.dir_set != 0;
    c.ticks_per_rad = s.ticks_per_rad;
    c.torque_ma = s.torque_ma;
    c.max_vel = s.max_vel;
    c.max_acc = s.max_acc;
    joints_[i]->setCal(c);  // checks every value; out-of-range ones keep the current value
  }
  return true;
}

void HlsHand::resetCal() {
  if (anyTorqueOn()) return;
  for (int i = 0; i < kNumJoints; ++i) {
    JointCal c;
    c.zero_ticks = kJoints[i].zero_ticks;
    c.invert = kJoints[i].invert;
    c.zero_set = false;
    c.dir_set = false;
    c.ticks_per_rad = kJoints[i].servo_per_joint * hls::kTicksPerRad;
    c.torque_ma = kDefaultTorqueMa;
    c.max_vel = kDefaultMaxVelRad;
    c.max_acc = kDefaultAccRad;
    joints_[i]->setCal(c);
  }
}

const char* HlsHand::changeId(uint8_t from, uint8_t to) {
  if (from > scs::kMaxId || to > scs::kMaxId || from == to) return "bad IDs";
  if (anyTorqueOn()) return "release first (R)";
  if (!bus_.ping(from)) return "old ID does not answer";
  if (bus_.ping(to)) return "new ID is already on the bus";
  bus_.writeByte(from, hls::reg::kTorqueEnable, 0);
  if (!bus_.writeByte(from, hls::reg::kLock, 0)) {
    bus_.writeByte(from, hls::reg::kLock, 1);  // the unlock may have landed with its ack lost
    return "unlock failed";
  }
  bus_.writeByte(from, hls::reg::kId, to);  // the ack may come under either ID: checked below
  bus_.pause(20000);                          // EEPROM write time
  bus_.writeByte(to, hls::reg::kLock, 1);    // lock again under the new ID ...
  bus_.writeByte(from, hls::reg::kLock, 1);  // ... and the old one, in case it did not change
  return bus_.ping(to) ? nullptr : "ID change not confirmed (B to scan)";
}
