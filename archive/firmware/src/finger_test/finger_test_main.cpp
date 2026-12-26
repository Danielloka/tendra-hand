// Finger test bench (env `finger_test`): one tendon finger on three 28BYJ-48 steppers + ULN2003.
//
// A standalone test firmware with its own main, separate from the hand firmware (src/main.cpp).
// It reuses the hand's stepper driver (Uln2003Stepper, half-step, smooth trapezoidal profile).
//
//   Motor  ULN2003 IN1..IN4      Joint
//   1      GPIO 15, 16, 17, 18   index_mcp_abd   (sideways)
//   2      GPIO 4, 5, 6, 7       index_mcp_flex  (knuckle bend, first joint after sideways)
//   3      GPIO 40, 39, 38, 37   index_pip       (middle joint; the DIP is linked to it)
//
// GPIO 37 is an octal-PSRAM pin on the N16R8: it only works because PSRAM stays disabled.
//
// All angles are MOTOR SHAFT degrees (not joint degrees: the tendon ratio is not calibrated yet).
// Positive should close the finger; flip a motor with `D n` if it runs the wrong way.
// Commands (one per line, in `pio device monitor` or tendra.finger_test):
//
//   1 <deg>  2 <deg>  3 <deg>   jog motor n by <deg> (relative, max +-360 per command)
//   G <a> <b> <c>               go to absolute positions [deg] (all three motors)
//   T [pct]                     test sequence to pct % of each motor's soft limits (default 80),
//                               from the zero pose: each motor alone, then a curl with a sideways
//                               wiggle. Any command ends it after the current move (X: stop now).
//   X                           stop all (smooth)
//   R                           release: brake smoothly, then all coils off (finger goes limp)
//   Z                           current pose = 0 (straighten the finger by hand first)
//   V <deg/s>                   speed for all motors (capped at the motor limit, ~88 deg/s)
//   L <n> <min> <max>           soft limits of motor n [deg], within +-360; targets are clamped.
//                               min <= 0 <= max. Refused if the motor is outside the new range.
//                               T refuses to run while any span is over 180 deg.
//   D <n>                       flip motor n's direction (only when stopped; pose becomes 0,
//                               limits reset to +-15)
//   S                           status -> "S a b c moving_mask"
//   I                           info
//
// Coils switch off after 1 s without motion (the 64:1 gearbox mostly holds the finger).
// Safety: all 12 motor pins go LOW first thing in setup(); nothing moves until a command.
#include <Arduino.h>

#include "config.h"
#include "uln2003_stepper.h"

namespace {

constexpr int kMotors = 3;
constexpr float kRadPerDeg = kDegToRad;
constexpr float kMaxJogDeg = 360.0f;
constexpr float kHardLimitDeg = 360.0f;  // L can't set soft limits beyond this
// T refuses to run while any motor's limits span more than this (e.g. the open limit setup).
constexpr float kMaxTestSpanDeg = 180.0f;
constexpr float kFlipLimitDeg = 15.0f;  // D resets the flipped motor's limits to +- this
// Real top speed: the driver caps every motor at kMotorMaxSpeed half-steps/s (~88 deg/s).
constexpr float kMaxSpeedDegS = kMotorMaxSpeed / kDefaultStepsPerRad / kRadPerDeg;
constexpr float kAccelDegS2 = 140.0f;  // ~1600 half-steps/s^2, the hand firmware's default
constexpr uint32_t kTestPauseMs = 400;

// Not const: L and D change limits and direction at runtime (the drivers keep a reference).
// Default soft limits are conservative motor angles until the tendon ratio is measured.
JointConfig g_cfg[kMotors] = {
    {"index_mcp_abd", {15, 16, 17, 18}, -45 * kDegToRad, 45 * kDegToRad, false},
    {"index_mcp_flex", {4, 5, 6, 7}, -15 * kDegToRad, 120 * kDegToRad, false},
    {"index_pip", {40, 39, 38, 37}, -15 * kDegToRad, 120 * kDegToRad, true},  // runs reversed (owner, 2026-12-10)
};

Uln2003Stepper g_motors[kMotors] = {
    Uln2003Stepper(g_cfg[0]), Uln2003Stepper(g_cfg[1]), Uln2003Stepper(g_cfg[2])};

float g_speed_deg_s = 70.0f;  // ~800 half-steps/s
bool g_release_pending = false;  // R: release the coils once every motor has braked to a stop

// ---- Test sequence: a list of target poses, each reached and then held for a short pause. ----
constexpr int kMaxTestSteps = 16;
float g_test_pose[kMaxTestSteps][kMotors];
int g_test_len = 0;
int g_test_step = -1;  // -1 = not running
bool g_test_waiting = false;
uint32_t g_test_arrived_ms = 0;

constexpr size_t kLineMax = 96;
char g_line[kLineMax];
size_t g_line_len = 0;
bool g_discard = false;  // rest of a too-long line is thrown away, never run

float posDeg(int i) { return g_motors[i].position() / kRadPerDeg; }
float targetDeg(int i) { return g_motors[i].target() / kRadPerDeg; }
bool anyMoving() {
  for (auto& m : g_motors) {
    if (m.isMoving()) return true;
  }
  return false;
}

void applySpeed() {
  for (auto& m : g_motors) m.setLimits(g_speed_deg_s * kRadPerDeg, kAccelDegS2 * kRadPerDeg);
}

void setTargetDeg(int i, float deg) { g_motors[i].setTarget(deg * kRadPerDeg); }

void stopTest() { g_test_step = -1; }

void addTestPose(float a, float b, float c) {
  if (g_test_len >= kMaxTestSteps) return;
  g_test_pose[g_test_len][0] = a;
  g_test_pose[g_test_len][1] = b;
  g_test_pose[g_test_len][2] = c;
  ++g_test_len;
}

// Moves to a share of each motor's soft limits, measured from the zero pose (finger straight):
// abd alone to both sides, mcp alone, pip alone, a curl (mcp + pip), a sideways wiggle while
// curled (3/4 range), then back to 0. Set the limits first (L, or the PC tool's limit setup).
void startTest(float pct) {
  const float f = pct / 100.0f;
  float hi[kMotors], lo[kMotors];
  for (int i = 0; i < kMotors; ++i) {
    hi[i] = f * g_cfg[i].max_rad / kRadPerDeg;
    lo[i] = f * g_cfg[i].min_rad / kRadPerDeg;
  }
  g_test_len = 0;
  addTestPose(hi[0], 0, 0);
  addTestPose(lo[0], 0, 0);
  addTestPose(0, 0, 0);
  addTestPose(0, hi[1], 0);
  addTestPose(0, 0, 0);
  addTestPose(0, 0, hi[2]);
  addTestPose(0, 0, 0);
  addTestPose(0, hi[1], hi[2]);
  addTestPose(0.75f * hi[0], hi[1], hi[2]);
  addTestPose(0.75f * lo[0], hi[1], hi[2]);
  addTestPose(0, hi[1], hi[2]);
  addTestPose(0, 0, 0);
  g_test_step = 0;
  g_test_waiting = false;
  for (int i = 0; i < kMotors; ++i) setTargetDeg(i, g_test_pose[0][i]);
  Serial.printf("TEST start %.0f%% of limits, steps=%d\n", pct, g_test_len);
}

void updateTest(uint32_t now_ms) {
  if (g_test_step < 0 || anyMoving()) return;
  if (!g_test_waiting) {
    g_test_waiting = true;
    g_test_arrived_ms = now_ms;
    Serial.printf("TEST %d/%d at %.1f %.1f %.1f\n", g_test_step + 1, g_test_len, posDeg(0),
                  posDeg(1), posDeg(2));
    return;
  }
  if (now_ms - g_test_arrived_ms < kTestPauseMs) return;
  g_test_waiting = false;
  if (++g_test_step >= g_test_len) {
    g_test_step = -1;
    Serial.println("TEST done");
    return;
  }
  for (int i = 0; i < kMotors; ++i) setTargetDeg(i, g_test_pose[g_test_step][i]);
}

void printStatus() {
  int mask = 0;
  for (int i = 0; i < kMotors; ++i) {
    if (g_motors[i].isMoving()) mask |= 1 << i;
  }
  Serial.printf("S %.1f %.1f %.1f %d\n", posDeg(0), posDeg(1), posDeg(2), mask);
}

void printInfo() {
  Serial.printf("I tendra FINGER_TEST firmware (3-motor finger rig, not the v0 hand) speed=%.0fdeg/s\n",
                g_speed_deg_s);
  for (int i = 0; i < kMotors; ++i) {
    const JointConfig& c = g_cfg[i];
    Serial.printf("I M%d %s pins=%d,%d,%d,%d limits=%.0f..%.0f invert=%d pos=%.1f\n", i + 1, c.name,
                  c.pins[0], c.pins[1], c.pins[2], c.pins[3], c.min_rad / kRadPerDeg,
                  c.max_rad / kRadPerDeg, c.invert ? 1 : 0, posDeg(i));
  }
}

int parseMotor(const char* tok) {
  if (tok == nullptr) return -1;
  const int n = atoi(tok);
  return (n >= 1 && n <= kMotors) ? n - 1 : -1;
}

bool parseFloat(const char* tok, float& out) {
  if (tok == nullptr) return false;
  char* end = nullptr;
  out = strtof(tok, &end);
  return end != tok && *end == '\0' && isfinite(out);
}

void handleLine(char* line) {
  stopTest();  // any command ends a running test sequence
  g_release_pending = false;  // ...and cancels a pending release (R sets it again)
  char* cmd = strtok(line, " \t");
  if (cmd == nullptr) return;
  const char c = static_cast<char>(toupper(static_cast<unsigned char>(cmd[0])));
  float v = 0;

  if (c >= '1' && c <= '3' && cmd[1] == '\0') {
    const int i = c - '1';
    if (!parseFloat(strtok(nullptr, " \t"), v)) return (void)Serial.println("ERR usage: n <deg>");
    if (v > kMaxJogDeg) v = kMaxJogDeg;
    if (v < -kMaxJogDeg) v = -kMaxJogDeg;
    setTargetDeg(i, targetDeg(i) + v);
    Serial.printf("OK M%d -> %.1f\n", i + 1, targetDeg(i));
  } else if (c == 'G') {
    float t[kMotors];
    for (float& x : t) {
      if (!parseFloat(strtok(nullptr, " \t"), x)) return (void)Serial.println("ERR usage: G a b c");
    }
    for (int i = 0; i < kMotors; ++i) setTargetDeg(i, t[i]);
    Serial.printf("OK -> %.1f %.1f %.1f\n", targetDeg(0), targetDeg(1), targetDeg(2));
  } else if (c == 'T') {
    float pct = 80.0f;
    const char* tok = strtok(nullptr, " \t");
    if (tok != nullptr && !parseFloat(tok, pct)) return (void)Serial.println("ERR usage: T [percent]");
    if (pct < 1.0f || pct > 100.0f) return (void)Serial.println("ERR percent must be 1..100");
    for (const JointConfig& j : g_cfg) {
      if ((j.max_rad - j.min_rad) / kRadPerDeg > kMaxTestSpanDeg) {
        return (void)Serial.println("ERR limits span over 180 deg: set the real limits first");
      }
    }
    startTest(pct);
  } else if (c == 'X') {
    for (auto& m : g_motors) m.stop();
    Serial.println("OK");
  } else if (c == 'R') {
    // Brake forward to a stop (no reversal), then loop() switches the coils off.
    for (auto& m : g_motors) m.stop();
    g_release_pending = true;
    Serial.println("OK releasing");
  } else if (c == 'Z') {
    if (anyMoving()) return (void)Serial.println("ERR moving");
    for (auto& m : g_motors) m.setZero();
    Serial.println("OK zero");
  } else if (c == 'V') {
    if (!parseFloat(strtok(nullptr, " \t"), v) || v < 1 || v > 200) {
      return (void)Serial.println("ERR usage: V <deg/s 1..200>");
    }
    g_speed_deg_s = v < kMaxSpeedDegS ? v : kMaxSpeedDegS;
    applySpeed();
    Serial.printf("OK speed=%.0f deg/s (motor cap %.0f)\n", g_speed_deg_s, kMaxSpeedDegS);
  } else if (c == 'L') {
    const int i = parseMotor(strtok(nullptr, " \t"));
    float lo = 0, hi = 0;
    if (i < 0 || !parseFloat(strtok(nullptr, " \t"), lo) || !parseFloat(strtok(nullptr, " \t"), hi) ||
        lo > 0 || hi < 0 || lo >= hi || lo < -kHardLimitDeg || hi > kHardLimitDeg) {
      return (void)Serial.println("ERR usage: L n min max (min <= 0 <= max, within +-360)");
    }
    if (g_motors[i].isMoving() || posDeg(i) < lo || posDeg(i) > hi) {
      return (void)Serial.println("ERR motor moving or outside the new limits: move it first");
    }
    g_cfg[i].min_rad = lo * kRadPerDeg;
    g_cfg[i].max_rad = hi * kRadPerDeg;
    Serial.printf("OK M%d limits %.0f..%.0f\n", i + 1, lo, hi);
  } else if (c == 'D') {
    const int i = parseMotor(strtok(nullptr, " \t"));
    if (i < 0) return (void)Serial.println("ERR usage: D n");
    if (g_motors[i].isMoving()) return (void)Serial.println("ERR moving");
    g_cfg[i].invert = !g_cfg[i].invert;
    g_motors[i].setZero();
    // The old limits pointed the other way: start again from a small symmetric range.
    g_cfg[i].min_rad = -kFlipLimitDeg * kRadPerDeg;
    g_cfg[i].max_rad = kFlipLimitDeg * kRadPerDeg;
    Serial.printf("OK M%d invert=%d, pose is now 0, limits +-%.0f\n", i + 1, g_cfg[i].invert ? 1 : 0,
                  kFlipLimitDeg);
  } else if (c == 'S') {
    printStatus();
  } else if (c == 'I') {
    printInfo();
  } else {
    Serial.println("ERR unknown command (1/2/3 G T X R Z V L D S I)");
  }
}

void readSerial() {
  while (Serial.available() > 0) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\n' || ch == '\r') {
      if (g_discard) {
        g_discard = false;
        g_line_len = 0;
      } else if (g_line_len > 0) {
        g_line[g_line_len] = '\0';
        handleLine(g_line);
        g_line_len = 0;
      }
    } else if (g_discard) {
      // skip until the end of the too-long line
    } else if (g_line_len < kLineMax - 1) {
      g_line[g_line_len++] = ch;
    } else {
      g_line_len = 0;
      g_discard = true;
      Serial.println("ERR line too long");
    }
  }
}

}  // namespace

void setup() {
  // Safety first: every motor pin LOW (coils off) before anything else runs.
  for (const JointConfig& j : g_cfg) {
    for (uint8_t pin : j.pins) {
      digitalWrite(pin, LOW);  // latch LOW before the output driver turns on
      pinMode(pin, OUTPUT);
    }
  }
  for (auto& m : g_motors) m.begin();
  applySpeed();
  Serial.begin(921600);  // native USB CDC: the value is ignored
  // Nothing moves until a command arrives.
}

void loop() {
  readSerial();
  const uint32_t now_us = micros();
  for (auto& m : g_motors) m.update(now_us);
  if (g_release_pending && !anyMoving()) {
    for (auto& m : g_motors) m.release();
    g_release_pending = false;
    Serial.println("OK released");
  }
  updateTest(now_us / 1000);
}
