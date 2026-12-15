// HlsHand: the V1 hand's 16 HLS joints on one bus, the bus schedule and the supervisor.
//
// Schedule (step(), called from loop()): every kGoalPeriodUs one SYNC WRITE sends the goal block
// (position, torque limit, speed backstop) of every holding joint; in between, one joint's state
// block is read per step, round robin (offline joints only every kOfflineRetryMs).
//
// Supervisor:
//   - Watchdog (off until the PC enables it with W): when no command arrives for `timeout`, the
//     hand keeps holding for `hold` (a short hiccup drops nothing), then RELAXES: every joint stops
//     and its torque limit is capped at kRelaxTorqueMa, so a stuck grip can't cook a servo. Only a
//     motion command (P J M X R, C i center: wake()) ends it; every holding joint is first
//     re-anchored where it is now, so full torque never pulls it back to the old goal. Polling
//     (S, F, H, ...) only feeds the timer.
//   - Supply: the median servo voltage below kSupplyLowV (for kSupplyLowMs) or above
//     kSupplyHighV releases every joint (fault SUPPLY on each).
//   - Current budget: when the summed servo current passes the supply budget (G), every torque
//     limit is scaled down together, and comes back slowly once there is room.
//
// Pure C++ (no Arduino), unit-tested on the PC (test/host/test_hls.cpp).
#pragma once

#include <stdint.h>

#include "cal_store.h"
#include "config_v1.h"
#include "hls_servo.h"
#include "scs_bus.h"

constexpr float kSupplyHighV = 7.6f;  // above the HLS's 7.4 V rating

// System fault bits (E).
namespace sysfault {
constexpr uint16_t kSupplyLow = 1 << 0;
constexpr uint16_t kSupplyHigh = 1 << 1;
}  // namespace sysfault

enum class LinkState : uint8_t { kOff, kOk, kHold, kRelax };

struct HandHealth {
  uint32_t loop_max_us = 0;
  uint32_t goal_frames = 0;
  uint32_t polls = 0;
  float v_median = 0.0f;
  float current_total_ma = 0.0f;
  float budget_scale = 1.0f;
};

class HlsHand {
 public:
  explicit HlsHand(ScsBus& bus);
  ~HlsHand();

  // Switches every servo off (broadcast, then one by one) and reads where they are. Nothing moves.
  void begin(uint32_t now_us, uint32_t now_ms);
  void step(uint32_t now_us, uint32_t now_ms);

  HlsServo& joint(int i) { return *joints_[i]; }
  const HlsServo& joint(int i) const { return *joints_[i]; }
  int indexOfId(uint8_t id) const;  // -1 if no joint has that servo ID

  void releaseAll();
  void stopAll();
  bool anyTorqueOn() const;
  bool anyMoving() const;

  // ----- supervisor -----
  // Any known command counts as a sign of life from the PC.
  void feed(uint32_t now_ms);
  // A motion command arrived: ends a relax (holding joints re-anchored where they are).
  void wake();
  void setWatchdog(uint32_t timeout_ms, uint32_t hold_ms, uint32_t now_ms);  // timeout 0 = off
  LinkState link() const { return link_; }
  uint32_t watchdogTimeout() const { return wd_timeout_ms_; }
  uint32_t watchdogHold() const { return wd_hold_ms_; }
  uint16_t systemFaults() const { return sys_faults_; }
  void clearFaults();
  bool setSupplyBudget(float ma);
  float supplyBudget() const { return budget_ma_; }
  HandHealth& health() { return health_; }
  // Torque units actually sent for joint i now (after heat, budget and watchdog caps).
  uint16_t effectiveTorque(int i) const;

  // ----- calibration -----
  void exportCal(StoredCal& out) const;
  // Applies a stored blob (invalid blobs are refused). Only while every joint is limp.
  bool importCal(const StoredCal& in);
  void resetCal();  // header defaults
  bool calFromFlash() const { return cal_from_flash_; }
  void setCalFromFlash(bool v) { cal_from_flash_ = v; }
  bool calDirty() const { return cal_dirty_; }
  void setCalDirty(bool v) { cal_dirty_ = v; }

  // Changes a servo's bus ID (EEPROM). Every joint limp, `from` answers, `to` does not.
  const char* changeId(uint8_t from, uint8_t to);  // nullptr = OK, else the reason
  ScsBus& bus() { return bus_; }

 private:
  void sendGoals();
  void pollNext(uint32_t now_ms);
  void supervise(uint32_t now_ms);

  ScsBus& bus_;
  HlsServo* joints_[kNumJoints];
  int poll_next_ = 0;
  uint32_t last_goal_us_ = 0;
  uint32_t last_step_us_ = 0;
  bool started_ = false;

  LinkState link_ = LinkState::kOff;
  bool relaxed_ = false;  // latched until wake()
  uint32_t wd_timeout_ms_ = 0;
  uint32_t wd_hold_ms_ = 2000;
  uint32_t last_feed_ms_ = 0;

  uint16_t sys_faults_ = 0;
  uint32_t low_since_ms_ = 0;
  bool low_ = false;
  float budget_ma_ = kDefaultSupplyBudgetMa;
  HandHealth health_;
  bool cal_from_flash_ = false;
  bool cal_dirty_ = false;
};
