#include "commands.h"

#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void Out::printf(const char* fmt, ...) {
  static char buf[1536];  // the longest reply (F, C) is ~1 kB
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  write(buf);
}

namespace {
// Appends to a line buffer without overflowing it.
struct Line {
  char buf[1400];
  size_t len = 0;
  void add(const char* fmt, ...) {
    if (len >= sizeof(buf) - 1) return;
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf + len, sizeof(buf) - len, fmt, ap);
    va_end(ap);
    if (n > 0) len += static_cast<size_t>(n);
    if (len > sizeof(buf) - 1) len = sizeof(buf) - 1;
  }
};

const char* linkName(LinkState s) {
  switch (s) {
    case LinkState::kOff: return "off";
    case LinkState::kOk: return "ok";
    case LinkState::kHold: return "hold";
    case LinkState::kRelax: return "relax";
  }
  return "?";
}
}  // namespace

// ----- tokens -----

const char* CommandHandler::next() { return strtok_r(nullptr, " \t", &save_); }

bool CommandHandler::end() { return next() == nullptr; }

bool CommandHandler::nextFloat(float& v) {
  const char* t = next();
  if (!t) return false;
  char* e = nullptr;
  v = strtof(t, &e);
  return e != t && *e == '\0' && isfinite(v);  // rejects nan, inf, "1.2x", ""
}

bool CommandHandler::nextLong(long& v) {
  const char* t = next();
  if (!t) return false;
  char* e = nullptr;
  v = strtol(t, &e, 10);
  return e != t && *e == '\0';
}

bool CommandHandler::nextJoint(int& i, bool allow_all) {
  long v;
  if (!nextLong(v)) return false;
  if (allow_all && v == 0) {
    i = -1;
    return true;
  }
  if (v < 1 || v > kNumJoints) return false;
  i = static_cast<int>(v - 1);
  return true;
}

// ----- dispatch -----

void CommandHandler::handleLine(char* line, uint32_t now_ms) {
  save_ = nullptr;
  const char* cmd = strtok_r(line, " \t", &save_);
  if (cmd == nullptr) return;
  if (cmd[1] != '\0' || !strchr("PJSFXRZMKVTBICWEHGN?", toupper(static_cast<unsigned char>(cmd[0]))))
    return err("bad command (send ? for the list)");
  // A known command is a sign of life (feeds the watchdog). Only motion commands (P J M X R,
  // C i center) end a watchdog relax: polling S/F must not make the hand pull again.
  hand_.feed(now_ms);
  switch (toupper(static_cast<unsigned char>(cmd[0]))) {
    case 'P': return cmdP();
    case 'J': return cmdJ();
    case 'S': return end() ? cmdS() : err("S takes no arguments");
    case 'F': return end() ? cmdF() : err("F takes no arguments");
    case 'X':
      hand_.wake();
      hand_.stopAll();
      return ok();
    case 'R':
      hand_.wake();
      hand_.releaseAll();
      return ok();
    case 'Z': return cmdZ();
    case 'M': return cmdM();
    case 'K': return cmdK();
    case 'V': return cmdV();
    case 'T': return cmdT();
    case 'B': return cmdB();
    case 'I': return cmdI();
    case 'C': return cmdC();
    case 'W': return cmdW(now_ms);
    case 'E': return cmdE();
    case 'H': return cmdH();
    case 'G': return cmdG();
    case 'N': return cmdN();
    case '?': return help();
  }
  err("bad command (send ? for the list)");
}

// ----- motion -----

void CommandHandler::cmdP() {
  float q[kNumJoints];
  for (int i = 0; i < kNumJoints; ++i) {
    if (!nextFloat(q[i])) return out_.printf("ERR P needs %d finite values\n", kNumJoints);
  }
  if (!end()) return out_.printf("ERR P needs %d finite values\n", kNumJoints);
  hand_.wake();
  uint32_t skipped = 0;
  for (int i = 0; i < kNumJoints; ++i) {
    HlsServo& j = hand_.joint(i);
    // offline, faulted, not set up, not calibrated, or could not switch on
    if (!j.readyForJoint() || !j.trySetTarget(q[i])) skipped |= 1ul << i;
  }
  if (skipped == 0) return ok();
  out_.printf("OK offline %lu\n", static_cast<unsigned long>(skipped));
}

void CommandHandler::cmdJ() {
  int i;
  float q;
  if (!nextJoint(i, false) || !nextFloat(q) || !end()) return err("usage: J <joint 1..16> <rad>");
  HlsServo& j = hand_.joint(i);
  hand_.wake();
  if (!j.readyForJoint() || !j.trySetTarget(q)) return out_.printf("ERR %s %s\n", j.name(), j.notReadyReason());
  ok();
}

void CommandHandler::cmdM() {
  int i;
  long n;
  if (!nextJoint(i, false) || !nextLong(n) || !end()) return err("usage: M <joint> <ticks>");
  HlsServo& j = hand_.joint(i);
  hand_.wake();
  if (!j.ready()) return out_.printf("ERR %s %s\n", j.name(), j.notReadyReason());
  j.moveRaw(n);
  if (!j.torqueOn()) return out_.printf("ERR %s %s\n", j.name(), j.notReadyReason());
  ok();
}

void CommandHandler::cmdS() {
  Line l;
  l.add("S");
  uint32_t moving = 0;
  for (int i = 0; i < kNumJoints; ++i) {
    l.add(" %.4f", hand_.joint(i).position());
    if (hand_.joint(i).isMoving()) moving |= 1ul << i;
  }
  l.add(" %lu\n", static_cast<unsigned long>(moving));
  out_.write(l.buf);
}

void CommandHandler::cmdF() {
  Line l;
  l.add("F");
  for (int i = 0; i < kNumJoints; ++i) {
    const HlsServo& j = hand_.joint(i);
    MotorFeedback fb;
    if (j.feedback(fb)) {
      const float ma = j.cal().invert ? -j.state().current_ma : j.state().current_ma;
      l.add(" %.4f,%.1f,%.0f,%.1f,%.0f,%u", fb.position_rad, fb.load_pct, fb.temperature_c, fb.voltage_v,
            ma, j.stateBits());
    } else {
      l.add(" nan,0,0,0,0,%u", j.stateBits());
    }
  }
  l.add("\n");
  out_.write(l.buf);
}

// ----- calibration and tuning -----

void CommandHandler::cmdZ() {
  if (!end()) return err("Z takes no arguments (one joint: C i zero)");
  if (hand_.anyTorqueOn()) return err("release first (R), then straighten the joints by hand");
  int n = 0;
  for (int i = 0; i < kNumJoints; ++i) {
    if (hand_.joint(i).online()) {
      hand_.joint(i).setZero();
      ++n;
    }
  }
  hand_.setCalDirty(true);
  out_.printf("OK zeroed %d joints (C save to keep)\n", n);
}

void CommandHandler::cmdK() {
  int i;
  float s;
  if (!nextJoint(i, false) || !nextFloat(s) || !end()) return err("usage: K <joint> <ticks per rad>");
  if (!(s >= 100.0f && s <= 5000.0f)) return err("scale must be 100..5000 ticks/rad");
  HlsServo& j = hand_.joint(i);
  if (!j.trySetScale(s)) return out_.printf("ERR %s is holding: R first, then K\n", j.name());
  hand_.setCalDirty(true);
  ok();
}

void CommandHandler::cmdV() {
  int i;
  float v, a;
  if (!nextJoint(i, true) || !nextFloat(v) || !nextFloat(a) || !end())
    return err("usage: V <joint|0> <rad/s> <rad/s^2>");
  if (!(v > 0.0f && v <= kMaxVelRad && a > 0.0f && a <= kMaxAccRad))
    return out_.printf("ERR need 0 < v <= %.1f and 0 < a <= %.1f\n", kMaxVelRad, kMaxAccRad);
  for (int k = 0; k < kNumJoints; ++k) {
    if ((i < 0 || k == i) && hand_.joint(k).isMoving())
      return out_.printf("ERR %s moving: change V when it stands still\n", hand_.joint(k).name());
  }
  for (int k = 0; k < kNumJoints; ++k) {
    if (i < 0 || k == i) hand_.joint(k).setLimits(v, a);
  }
  hand_.setCalDirty(true);
  ok();
}

void CommandHandler::cmdT() {
  int i;
  float ma;
  if (!nextJoint(i, true) || !nextFloat(ma) || !end()) return err("usage: T <joint|0> <mA>");
  if (!(ma >= kMinTorqueMa && ma <= kMaxTorqueMa))
    return out_.printf("ERR torque limit must be %.0f..%.0f mA\n", kMinTorqueMa, kMaxTorqueMa);
  for (int k = 0; k < kNumJoints; ++k) {
    if (i < 0 || k == i) hand_.joint(k).setTorqueMa(ma);
  }
  hand_.setCalDirty(true);
  ok();
}

void CommandHandler::cmdG() {
  float ma;
  if (!nextFloat(ma) || !end()) return err("usage: G <mA>");
  if (!hand_.setSupplyBudget(ma)) return out_.printf("ERR budget must be 500..%.0f mA\n", kMaxSupplyBudgetMa);
  hand_.setCalDirty(true);
  ok();
}

void CommandHandler::cmdC() {
  const char* a = next();
  if (a == nullptr) {  // show
    Line l;
    l.add("C dirty=%d flash=%d budget=%.0f", hand_.calDirty() ? 1 : 0, hand_.calFromFlash() ? 1 : 0,
          hand_.supplyBudget());
    for (int i = 0; i < kNumJoints; ++i) {
      const HlsServo& j = hand_.joint(i);
      const JointCal& c = j.cal();
      // calibrated: 0 none, 1 zero only, 2 direction only, 3 both (P/J allowed)
      const int calib = (c.zero_set ? 1 : 0) | (c.dir_set ? 2 : 0);
      l.add(" %s:%d:%d:%.2f:%.0f:%d:%d:%d:%d", j.name(), c.zero_ticks, c.invert ? -1 : 1, c.ticks_per_rad,
            c.torque_ma, calib, j.setUp() ? 1 : 0, j.servoMinLimit(), j.servoMaxLimit());
    }
    l.add("\n");
    return out_.write(l.buf);
  }
  if (!strcmp(a, "save")) {
    if (!end()) return err("usage: C save");
    StoredCal s;
    hand_.exportCal(s);
    if (!store_.save(s)) return err("flash write failed");
    hand_.setCalDirty(false);
    hand_.setCalFromFlash(true);
    return out_.printf("OK saved\n");
  }
  if (!strcmp(a, "load")) {
    if (!end()) return err("usage: C load");
    if (hand_.anyTorqueOn()) return err("release first (R)");
    StoredCal s;
    if (!store_.load(s) || !hand_.importCal(s)) return err("no valid calibration in flash");
    hand_.setCalDirty(false);
    hand_.setCalFromFlash(true);
    return ok();
  }
  if (!strcmp(a, "defaults")) {
    if (!end()) return err("usage: C defaults");
    if (hand_.anyTorqueOn()) return err("release first (R)");
    hand_.resetCal();
    hand_.setCalDirty(true);
    hand_.setCalFromFlash(false);
    return out_.printf("OK header defaults (C save to keep)\n");
  }
  // C <joint> <action> [arg]
  char* e = nullptr;
  const long v = strtol(a, &e, 10);
  if (e == a || *e != '\0' || v < 1 || v > kNumJoints) return err("usage: C [save|load|defaults] or C <joint> <action>");
  HlsServo& j = hand_.joint(static_cast<int>(v - 1));
  const char* act = next();
  if (act == nullptr) return err("usage: C <joint> zero|dir 1|dir -1|init|limits|center");

  if (!strcmp(act, "center")) {
    if (!end()) return err("usage: C <joint> center");
    if (j.cal().zero_set)
      return out_.printf("ERR %s has a zero (tendon on?): not centring. C defaults first if the spool is off\n",
                         j.name());
    hand_.wake();
    if (!j.ready()) return out_.printf("ERR %s %s\n", j.name(), j.notReadyReason());
    if (!j.moveToTicks(hls::kTicksCenter)) return out_.printf("ERR %s %s\n", j.name(), j.notReadyReason());
    return out_.printf("OK %s moving to the centre (2048)\n", j.name());
  }
  // Everything else changes how ticks are read or written: only with this joint limp.
  if (j.torqueOn()) return out_.printf("ERR %s holds: release first (R)\n", j.name());
  if (!strcmp(act, "zero")) {
    if (!end()) return err("usage: C <joint> zero");
    if (!j.online()) return out_.printf("ERR %s offline\n", j.name());
    j.setZero();
    hand_.setCalDirty(true);
    return out_.printf("OK %s zero = %d (C save to keep)\n", j.name(), j.cal().zero_ticks);
  }
  if (!strcmp(act, "dir")) {
    long d;
    if (!nextLong(d) || (d != 1 && d != -1) || !end()) return err("usage: C <joint> dir 1|-1");
    j.setDirection(d < 0, true);
    hand_.setCalDirty(true);
    return out_.printf("OK %s dir %ld (C save to keep)\n", j.name(), d);
  }
  if (!strcmp(act, "init")) {
    if (!end()) return err("usage: C <joint> init");
    if (!j.online()) return out_.printf("ERR %s offline\n", j.name());
    if (!j.initSingleTurn()) return out_.printf("ERR %s init not confirmed (C to check)\n", j.name());
    return out_.printf("OK %s is a position servo, limits 0..4095 (saved in the servo)\n", j.name());
  }
  if (!strcmp(act, "limits")) {
    if (!end()) return err("usage: C <joint> limits");
    if (!j.online()) return out_.printf("ERR %s offline\n", j.name());
    if (!j.calibrated()) return out_.printf("ERR %s not calibrated yet (C %ld zero, C %ld dir 1|-1)\n", j.name(), v, v);
    long lo, hi;
    j.jointTickRange(lo, hi);
    lo -= kServoLimitMarginTicks;
    hi += kServoLimitMarginTicks;
    if (lo < hls::kTicksMin || hi > hls::kTicksMax)
      return out_.printf("ERR %s range %ld..%ld crosses the 0/4095 seam: re-mount the spool near the centre\n",
                         j.name(), lo, hi);
    if (!j.writeJointLimits()) return out_.printf("ERR %s limits not confirmed (C to check)\n", j.name());
    return out_.printf("OK %s servo limits %ld..%ld (saved in the servo)\n", j.name(), lo, hi);
  }
  err("usage: C <joint> zero|dir 1|dir -1|init|limits|center");
}

// ----- bus -----

void CommandHandler::cmdB() {
  if (!end()) return err("B takes no arguments");
  if (hand_.anyTorqueOn()) return err("release first (R): a scan pauses the goal stream");
  Line l;
  l.add("B");
  hand_.bus().setTimeout(1500);
  for (int id = 0; id <= scs::kMaxId; ++id) {
    if (hand_.bus().ping(static_cast<uint8_t>(id))) l.add(" %d", id);
  }
  hand_.bus().setTimeout(kServoReplyTimeoutUs);
  l.add("\n");
  out_.write(l.buf);
}

void CommandHandler::cmdN() {
  long from, to;
  if (!nextLong(from) || !nextLong(to) || !end() || from < 0 || from > scs::kMaxId || to < 0 || to > scs::kMaxId)
    return err("usage: N <old id> <new id>  (0..253)");
  const char* why = hand_.changeId(static_cast<uint8_t>(from), static_cast<uint8_t>(to));
  if (why) return err(why);
  out_.printf("OK servo %ld is now ID %ld (saved in the servo). Label it!\n", from, to);
}

// ----- info, faults, health -----

void CommandHandler::cmdI() {
  if (!end()) return err("I takes no arguments");
  Line l;
  l.add("I tendra-hand fw " FIRMWARE_VERSION " hand=" HAND_VARIANT " joints=%d proto=%d cal=%s", kNumJoints,
        PROTOCOL_VERSION, hand_.calFromFlash() ? "flash" : "defaults");
  for (int i = 0; i < kNumJoints; ++i) {
    const HlsServo& j = hand_.joint(i);
    // name:ticks_per_rad:zero_ticks:online
    l.add(" %s:%.2f:%d:%d", j.name(), j.scale(), j.cal().zero_ticks, j.online() ? 1 : 0);
  }
  l.add("\n");
  out_.write(l.buf);
}

void CommandHandler::cmdW(uint32_t now_ms) {
  const char* t = next();
  if (t == nullptr)
    return out_.printf("W %lu %lu %s\n", static_cast<unsigned long>(hand_.watchdogTimeout()),
                       static_cast<unsigned long>(hand_.watchdogHold()), linkName(hand_.link()));
  char* e = nullptr;
  const long ms = strtol(t, &e, 10);
  if (e == t || *e != '\0') return err("usage: W <timeout ms> [hold ms]  (W 0 = off)");
  long hold = 2000;
  const char* h = next();
  if (h) {
    hold = strtol(h, &e, 10);
    if (e == h || *e != '\0' || !end()) return err("usage: W <timeout ms> [hold ms]");
  }
  if (ms != 0 && (ms < 50 || ms > 10000)) return err("timeout must be 0 (off) or 50..10000 ms");
  if (hold < 0 || hold > 60000) return err("hold must be 0..60000 ms");
  hand_.setWatchdog(static_cast<uint32_t>(ms), static_cast<uint32_t>(hold), now_ms);
  ok();
}

void CommandHandler::cmdE() {
  const char* a = next();
  if (a && !strcmp(a, "clear") && end()) {
    hand_.clearFaults();
    return out_.printf("OK faults cleared (joints stay limp until their next target)\n");
  }
  if (a) return err("usage: E | E clear");
  Line l;
  l.add("E %u", hand_.systemFaults());
  for (int i = 0; i < kNumJoints; ++i) {
    const HlsServo& j = hand_.joint(i);
    l.add(" %u", static_cast<unsigned>(j.faults() | (j.servoErrorBits() << 8)));
  }
  l.add("\n");
  out_.write(l.buf);
}

void CommandHandler::cmdH() {
  if (!end()) return err("H takes no arguments");
  HandHealth& h = hand_.health();
  int online = 0, holding = 0;
  for (int i = 0; i < kNumJoints; ++i) {
    online += hand_.joint(i).online() ? 1 : 0;
    holding += hand_.joint(i).torqueOn() ? 1 : 0;
  }
  out_.printf(
      "H online=%d holding=%d link=%s supply_v=%.2f current_ma=%.0f budget_ma=%.0f budget_scale=%.2f "
      "loop_max_us=%lu goal_frames=%lu polls=%lu bus_timeouts=%lu bad_frames=%lu sys_faults=%u\n",
      online, holding, linkName(hand_.link()), h.v_median, h.current_total_ma, hand_.supplyBudget(), h.budget_scale,
      static_cast<unsigned long>(h.loop_max_us), static_cast<unsigned long>(h.goal_frames),
      static_cast<unsigned long>(h.polls), static_cast<unsigned long>(hand_.bus().timeouts()),
      static_cast<unsigned long>(hand_.bus().badFrames()), hand_.systemFaults());
  h.loop_max_us = 0;  // a fresh maximum for the next H
}

void CommandHandler::help() {
  out_.printf(
      "? P q1..q16 | J i q | S | F | X | R | Z | M i ticks | K i tpr | V i|0 v a | T i|0 mA | B | I | "
      "C [save|load|defaults] | C i zero|dir 1|dir -1|init|limits|center | W ms [hold] | E [clear] | H | "
      "G mA | N old new   (firmware/README.md)\n");
}
