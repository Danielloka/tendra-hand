// HLS3606M bench test (env `hls_test`): talk to a few Feetech HLS3606M servos on one TTL bus.
//
// Wiring: ESP32-S3 GPIO 17 (TX) -> URT "TX", GPIO 18 (RX) -> URT "RX", GND <-> GND (same as the v1
// hand). Servo power comes from the 5 V supply into the URT board, never from the ESP32.
//
// HLS servos speak the same packet format as the SCS0009 (FF FF ID LEN INSTR .. CHK), so this reuses
// ScsBus for framing, checksum and echo handling. Differences handled here: HLS registers are
// LITTLE-endian (low byte at the lower address) and the memory map is the STS/HLS one.
// Spec sheet (HLS3606M-C001, A/0, 2024-04-22): 4.5-7.4 V, 1 Mbps default, ID 0-253, 4096 ticks per
// turn, centre 2048, mode 0 = position servo, address 44 = target torque ("constant force").
//
// Commands (one per line, `pio device monitor`). Angles are degrees from the centre (2048 = 0 deg):
//   help                  this list
//   scan                  ping IDs 0..253, list the servos found
//   info <id>             all settings + live feedback of one servo
//   id <old> <new>        change a servo's ID (EEPROM). Connect ONLY that servo. All ship as ID 1.
//   limits <id> <min> <max>  angle limits in ticks (EEPROM), 0 <= min < max <= 4095. The servos ship
//                         with 0..0 = multi-turn mode, which this test refuses to move: `limits 1 0 4095`.
//   on <id>               torque on, holding where it is now (no jump)
//   off [id]              torque off (limp); without id: every servo
//   move <id> <deg>       go to an absolute angle (torque on first), clamped to +-limit
//   jog <id> <deg>        move relative to the current goal
//   test <id|all>         0, +45, -45, +90, -90, 0 deg with live feedback; servos one at a time
//   test sync             the same steps with every servo moving together (max 3, one SYNC WRITE)
//   all <deg>             scan, then move every servo found (max 3) to <deg> together
//   sweep [n]             all servos together, n times (default 2, max 5) +170 / -170 deg at 360 deg/s,
//                         torque = most the 2.5 A budget allows (128 for 3); settings restored after
//   pose <deg|x> ..       one angle per found servo (ID order), moved together; x = leave that one alone
//   fb                    one compact feedback line per servo (FB id deg deg/s load% mA V C torque err)
//   spin [n]              all servos together n full turns forward, then back (default 2, max 5), 360 deg/s,
//                         in wheel mode (RAM only, EEPROM locked); position mode is restored after
//   turn <id|all> <deg>   turn by deg (10..1800 either way) in wheel mode at the set speed, then limp
//   watch <id>            stream feedback 10x per second until you press Enter
//   speed <deg/s>         move speed (default 90, max 360)
//   torque <n>            current limit written with every move, raw 1..170 (x ~6.5 mA; default 80)
//   vmin <V>              voltage abort threshold, 4.2..5.5 (default 4.5)
//   limit <deg>           soft angle limit +-deg around the centre (default 90, max 170)
//
// Safety: nothing is driven at boot except the UART; a broadcast "torque off" goes out first, and no
// servo moves before a move/jog/test command. Any key during a test turns every servo off. A move is
// aborted (torque off) after 3 readings in a row below vmin (4.5 V), on a servo error, on a stall (>70 % load for 0.5 s) or a
// timeout (1.5 x the move time at the set speed + 2 s). `all` / `test sync` refuse when servos x torque could pass 2.5 A;
// `sweep` / `spin` set their own torque from that budget (128 for 3 servos).
// Only mode 0 with real angle limits (min < max) is moved; goals stay inside 0..4095.
// To confirm on the bench: torque unit (Feetech example: n x 6.5 mA) and speed unit (assumed ticks/s).
#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "scs_bus.h"
#include "scs_uart_port.h"

namespace {

constexpr int kRxPin = 18;  // ESP32 RX <- URT RX
constexpr int kTxPin = 17;  // ESP32 TX -> URT TX
constexpr uint32_t kBusBaud = 1000000;

// HLS / STS memory table (little-endian 16-bit values).
namespace hreg {
constexpr uint8_t kModel = 3;          // 2 B, read-only
constexpr uint8_t kId = 5;             // EEPROM
constexpr uint8_t kBaud = 6;           // EEPROM, 0 = 1 Mbps
constexpr uint8_t kMinAngle = 9;       // EEPROM, 2 B
constexpr uint8_t kMaxAngle = 11;      // EEPROM, 2 B
constexpr uint8_t kOffset = 31;        // EEPROM, 2 B
constexpr uint8_t kMode = 33;          // EEPROM, 0 = position servo
constexpr uint8_t kTorqueEnable = 40;  // 0 = off, 1 = on
constexpr uint8_t kAcc = 41;           // goal block: acc, pos(2), torque(2), speed(2)
constexpr uint8_t kLock = 55;          // 0 = EEPROM writable, 1 = locked
constexpr uint8_t kPresentPos = 56;    // feedback block 56..70
constexpr uint8_t kFeedbackLen = 15;   // pos(2) speed(2) load(2) volt temp .. moving .. current(2)
}  // namespace hreg

constexpr float kTicksPerDeg = 4096.0f / 360.0f;
constexpr int kCenter = 2048;
float g_min_volts = 4.5f;  // abort threshold; `vmin` lowers it to >= 4.2 (servo cuts off at 4.0)
constexpr float kCurrentMaPerUnit = 6.5f;  // bench 2026-12-15: current plateaued at ~520 mA with torque 80
// Speed registers count in 50 ticks/s (0.732 rpm). Bench 2026-12-15: present speed 20 while turning
// ~1150 ticks/s. Goal speed uses the same unit.
constexpr float kTicksPerSecPerSpeedUnit = 50.0f;
constexpr uint16_t kMaxTorque = 170;  // ~1.1 A
constexpr int kStallLoad = 700;       // 70 % of max
constexpr uint8_t kAccel = 50;  // x100 ticks/s^2 (~440 deg/s^2): soft starts and stops
constexpr int kMaxSync = 3;                  // `all` / `test sync` handle at most this many servos
constexpr float kSyncCurrentBudgetMa = 2500; // 5 V / 3 A adapter, with margin

HardwareSerial& g_uart = Serial1;
ScsUartPort g_port(g_uart);
ScsBus g_bus(g_port, 3000);

float g_speed_deg_s = 90.0f;
uint16_t g_torque = 80;  // ~0.5 A if the unit is 6.5 mA (stall is ~1.1 A at 5 V)
float g_limit_deg = 90.0f;
int16_t g_goal[254];  // last goal per ID, in ticks (for jog); -1 = unknown
uint8_t g_found[254];
int g_found_n = 0;

struct Feedback {
  int pos;
  int speed;
  int load;  // 0.1 % of max
  float volts;
  int temp_c;
  bool moving;
  float current_ma;
  uint8_t error;
};

uint16_t le16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
int signMag(uint16_t raw, int bit) { return scs::signMag(raw, bit); }
float ticksToDeg(int t) { return (t - kCenter) / kTicksPerDeg; }
int degToTicks(float d) { return kCenter + static_cast<int>(lroundf(d * kTicksPerDeg)); }

bool validId(long id) { return id >= 0 && id <= 253; }

bool readFeedback(uint8_t id, Feedback& fb) {
  uint8_t d[hreg::kFeedbackLen];
  if (!g_bus.read(id, hreg::kPresentPos, d, sizeof(d))) return false;
  fb.pos = signMag(le16(d + 0), 15);
  fb.speed = signMag(le16(d + 2), 15);
  fb.load = signMag(le16(d + 4), 10);
  fb.volts = d[6] / 10.0f;
  fb.temp_c = d[7];
  fb.moving = d[10] != 0;  // address 66
  fb.current_ma = signMag(le16(d + 13), 15) * kCurrentMaPerUnit;  // address 69
  fb.error = g_bus.lastError();
  return true;
}

void printFeedback(uint8_t id, const Feedback& fb) {
  Serial.printf("  ID %3u  pos %7.1f deg (%4d)  speed %5.0f deg/s  load %5.1f %%  current %6.0f mA  %.1f V  %d C%s",
                id, ticksToDeg(fb.pos), fb.pos, fb.speed * kTicksPerSecPerSpeedUnit / kTicksPerDeg, fb.load / 10.0f, fb.current_ma, fb.volts,
                fb.temp_c, fb.moving ? "  moving" : "");
  if (fb.error) Serial.printf("  ERROR 0x%02X", fb.error);
  Serial.println();
}

bool torque(uint8_t id, bool on) { return g_bus.writeByte(id, hreg::kTorqueEnable, on ? 1 : 0); }

// Broadcast has no reply, so send it 3 times: one corrupted packet must not leave a servo on.
void broadcastTorqueOff() {
  for (int k = 0; k < 3; ++k) {
    torque(scs::kBroadcastId, false);
    delay(3);
  }
}

void allOff() {
  broadcastTorqueOff();
  memset(g_goal, 0xFF, sizeof(g_goal));  // all -1: the next move starts from where the horn is
  Serial.println("ALL TORQUE OFF");
}

// Position-mode check: only mode 0 with real angle limits is safe to move with absolute goals.
bool checkMode(uint8_t id) {
  uint8_t mode = 0xFF;
  if (!g_bus.read(id, hreg::kMode, &mode, 1)) {
    Serial.printf("ERR ID %u does not answer\n", id);
    return false;
  }
  if (mode != 0) {
    Serial.printf("ERR ID %u is in mode %u, not 0 (position). Not moving it.\n", id, mode);
    return false;
  }
  uint8_t lo[2] = {0, 0}, hi[2] = {0, 0};
  if (!g_bus.read(id, hreg::kMinAngle, lo, 2) || !g_bus.read(id, hreg::kMaxAngle, hi, 2) ||
      le16(lo) >= le16(hi)) {
    Serial.printf("ERR ID %u angle limits %u..%u (multi-turn or unreadable). Not moving it.\n", id,
                  le16(lo), le16(hi));
    return false;
  }
  return true;
}

// Goal speed in servo units (50 ticks/s each); never 0, which would mean maximum speed.
uint16_t speedUnits() {
  const long u = lroundf(g_speed_deg_s * kTicksPerDeg / kTicksPerSecPerSpeedUnit);
  return static_cast<uint16_t>(u < 1 ? 1 : u);
}

bool writeGoal(uint8_t id, int ticks) {
  if (ticks < 0 || ticks > 4095) {
    Serial.printf("ERR goal %d ticks is outside 0..4095, not sent\n", ticks);
    return false;
  }
  const uint16_t speed = speedUnits();
  uint8_t d[7] = {kAccel,
                  static_cast<uint8_t>(ticks & 0xFF), static_cast<uint8_t>(ticks >> 8),
                  static_cast<uint8_t>(g_torque & 0xFF), static_cast<uint8_t>(g_torque >> 8),
                  static_cast<uint8_t>(speed & 0xFF), static_cast<uint8_t>(speed >> 8)};
  return g_bus.write(id, hreg::kAcc, d, sizeof(d));
}

// Torque on without a jump: goal = present position first.
bool holdHere(uint8_t id) {
  if (!checkMode(id)) return false;
  Feedback fb;
  if (!readFeedback(id, fb)) return false;
  if (fb.pos < 0 || fb.pos > 4095) {
    Serial.printf("ERR ID %u is at %d ticks, past the 0/4095 seam (horn turned by hand?). Type `watch %u`,\n"
                  "    turn the horn by hand until pos is near 0 deg (2048), press Enter, then try again.\n",
                  id, fb.pos, id);
    return false;
  }
  if (!writeGoal(id, fb.pos) || !torque(id, true)) return false;
  g_goal[id] = fb.pos;
  return true;
}

void scan();

// Safety checks on one feedback sample: low voltage (3 in a row), servo error bits, stall (load
// > 70 % for 0.5 s). Prints the reason and returns false when the move must stop.
bool sampleOk(uint8_t id, const Feedback& fb, int& low_count, uint32_t& stall_since) {
  // One low sample is usually a loose contact; abort after 3 in a row.
  if (fb.volts > 0 && fb.volts < g_min_volts) {
    ++low_count;
    Serial.printf("WARN ID %u supply %.1f V (below %.1f V, %d/3)\n", id, fb.volts, g_min_volts, low_count);
    if (low_count >= 3) {
      Serial.println("ERR supply stayed low: supply too weak or a loose wire/plug");
      return false;
    }
  } else {
    low_count = 0;
  }
  if (fb.error) {
    printFeedback(id, fb);
    Serial.println("ERR servo reports an error (bit 0x01 voltage, 0x04 heat, 0x20 overload)");
    return false;
  }
  // "Load" is really the motor's drive (PWM) level: near top speed it is high on a free servo too,
  // so it only counts as a stall when the servo is also (almost) not turning.
  if (abs(fb.load) > kStallLoad && abs(fb.speed) <= 2) {
    if (!stall_since) stall_since = millis();
    if (millis() - stall_since > 500) {
      printFeedback(id, fb);
      Serial.printf("ERR ID %u stall (load > 70 %% for 0.5 s): blocked or too heavy\n", id);
      return false;
    }
  } else {
    stall_since = 0;
  }
  return true;
}

// Watches servos `ids` until each reaches `ticks` (prints feedback every 100 ms). Aborts with every
// servo off on a key press, no answer, low voltage (3 readings in a row), a servo error, a stall
// (load > 70 % for 0.5 s) or a timeout (time the move needs at the set speed x 1.5 + 2 s).
bool waitArrive(const uint8_t* ids, const int* ticks, const int* from, int n) {
  if (n < 1 || n > kMaxSync) return false;
  int max_dist = 0;
  for (int i = 0; i < n; ++i) max_dist = max(max_dist, abs(ticks[i] - from[i]));
  const uint32_t timeout_ms =
      2000 + static_cast<uint32_t>(1500.0f * max_dist / (speedUnits() * kTicksPerSecPerSpeedUnit));
  const uint32_t start = millis();
  uint32_t last_print = 0;
  uint32_t stall_since[kMaxSync] = {};
  int low_count[kMaxSync] = {};
  bool done[kMaxSync] = {};
  while (millis() - start < timeout_ms) {
    if (Serial.available()) {
      allOff();
      return false;
    }
    const bool print = millis() - last_print >= 100;
    if (print) last_print = millis();
    int arrived = 0;
    for (int i = 0; i < n; ++i) {
      const uint8_t id = ids[i];
      Feedback fb;
      if (!readFeedback(id, fb)) {
        Serial.printf("ERR ID %u stopped answering\n", id);
        allOff();
        return false;
      }
      if (!sampleOk(id, fb, low_count[i], stall_since[i])) {
        allOff();
        return false;
      }
      if (print) printFeedback(id, fb);
      if (millis() - start > 150 && !fb.moving && abs(fb.pos - ticks[i]) <= 12) {
        if (!done[i] && !print) printFeedback(id, fb);
        done[i] = true;
      }
      if (done[i]) ++arrived;
    }
    if (arrived == n) return true;
    delay(10);
  }
  Serial.println("ERR goal not reached in time (blocked? torque limit too low?)");
  allOff();
  return false;
}

float clampDeg(float deg) {
  if (deg > g_limit_deg) return g_limit_deg;
  if (deg < -g_limit_deg) return -g_limit_deg;
  return deg;
}

// Torque on (holding in place) if it is off or the goal is unknown. False = refused.
bool ensureHolding(uint8_t id) {
  uint8_t enabled = 0;
  if (!g_bus.read(id, hreg::kTorqueEnable, &enabled, 1)) {
    Serial.printf("ERR ID %u does not answer\n", id);
    return false;
  }
  if (enabled && g_goal[id] >= 0) return true;
  return holdHere(id);
}

// Absolute move; when `wait`, prints feedback until it arrives. False = aborted.
bool moveTo(uint8_t id, float deg, bool wait) {
  deg = clampDeg(deg);
  if (!ensureHolding(id)) return false;
  const int from = g_goal[id];
  const int ticks = degToTicks(deg);
  if (!writeGoal(id, ticks)) {
    Serial.printf("ERR ID %u: goal not acknowledged\n", id);
    return false;
  }
  g_goal[id] = ticks;
  Serial.printf("OK ID %u -> %.1f deg\n", id, deg);
  if (!wait) return true;
  return waitArrive(&id, &ticks, &from, 1);
}

// Moves the found servos (max 3) together, each to its own angle: one SYNC WRITE, so they start at
// the same time. `degs[i]` belongs to g_found[i]; a NaN entry leaves that servo alone (not moved,
// torque untouched).
bool movePose(const float* degs) {
  if (g_found_n == 0) scan();
  if (g_found_n == 0) return false;
  if (g_found_n > kMaxSync) {
    Serial.printf("ERR moving together handles at most %d servos\n", kMaxSync);
    return false;
  }
  uint8_t ids[kMaxSync];
  float goal_deg[kMaxSync];
  int n = 0;
  for (int i = 0; i < g_found_n; ++i) {
    if (isnan(degs[i])) continue;
    ids[n] = g_found[i];
    goal_deg[n++] = clampDeg(degs[i]);
  }
  if (n == 0) {
    Serial.println("ERR nothing to move (all x)");
    return false;
  }
  // Budget over every found servo: a skipped (x) one may still be holding and drawing current.
  const float budget_ma = g_found_n * g_torque * kCurrentMaPerUnit;
  if (budget_ma > kSyncCurrentBudgetMa) {
    Serial.printf("ERR %d servos x torque %u could draw %.0f mA, over the %.0f mA supply budget. "
                  "Lower `torque` (max %u for %d servos).\n",
                  g_found_n, g_torque, budget_ma, kSyncCurrentBudgetMa,
                  static_cast<unsigned>(kSyncCurrentBudgetMa / (g_found_n * kCurrentMaPerUnit)), g_found_n);
    return false;
  }
  const uint16_t speed = speedUnits();
  uint8_t data[kMaxSync * 7];
  int t[kMaxSync], from[kMaxSync];
  for (int i = 0; i < n; ++i) {
    if (!ensureHolding(ids[i])) {
      allOff();
      return false;
    }
    from[i] = g_goal[ids[i]];
    const int ticks = degToTicks(goal_deg[i]);
    t[i] = ticks;
    uint8_t* d = data + 7 * i;
    d[0] = kAccel;
    d[1] = static_cast<uint8_t>(ticks & 0xFF);
    d[2] = static_cast<uint8_t>(ticks >> 8);
    d[3] = static_cast<uint8_t>(g_torque & 0xFF);
    d[4] = static_cast<uint8_t>(g_torque >> 8);
    d[5] = static_cast<uint8_t>(speed & 0xFF);
    d[6] = static_cast<uint8_t>(speed >> 8);
  }
  uint8_t pkt[scs::kMaxPacket];
  const size_t len = scs::buildSyncWrite(pkt, hreg::kAcc, 7, ids, data, n);
  if (len == 0) return false;
  g_port.clearInput();
  g_port.write(pkt, len);  // broadcast: no reply
  Serial.print("OK");
  for (int i = 0; i < n; ++i) {
    g_goal[ids[i]] = t[i];
    Serial.printf("  ID %u -> %.1f deg", ids[i], goal_deg[i]);
  }
  Serial.println();
  return waitArrive(ids, t, from, n);
}

// Moves every found servo (max 3) to `deg` together.
bool moveAll(float deg, bool rescan) {
  if (rescan) scan();
  float degs[kMaxSync];
  for (int i = 0; i < kMaxSync; ++i) degs[i] = deg;
  return movePose(degs);
}

// fb: one compact line per found servo, for the UI board:
// FB <id> <deg> <deg/s> <load %> <mA> <V> <C> <torque on 0/1> <error>
void compactFeedback() {
  if (g_found_n == 0) scan();
  for (int i = 0; i < g_found_n; ++i) {
    const uint8_t id = g_found[i];
    Feedback fb;
    uint8_t en = 0;
    if (!readFeedback(id, fb) || !g_bus.read(id, hreg::kTorqueEnable, &en, 1)) {
      Serial.printf("FB %u none\n", id);
      continue;
    }
    Serial.printf("FB %u %.1f %.0f %.1f %.0f %.1f %d %u %u\n", id, ticksToDeg(fb.pos),
                  fb.speed * kTicksPerSecPerSpeedUnit / kTicksPerDeg, fb.load / 10.0f, fb.current_ma, fb.volts,
                  fb.temp_c, en, fb.error);
  }
}

bool testSync() {
  static const float kSteps[] = {0, 45, -45, 90, -90, 0};
  scan();
  Serial.println("TEST SYNC: all servos together (press Enter to stop: torque off)");
  for (float deg : kSteps) {
    if (!moveAll(deg, false)) {
      Serial.println("TEST SYNC aborted");
      return false;
    }
    delay(300);
  }
  allOff();
  Serial.println("TEST SYNC done, torque off");
  return true;
}

// sweep [n]: every servo together, n times 0 -> +170 -> -170 deg, then back to 0, at 360 deg/s.
// Uses its own speed, angle and torque for this run only (torque = the most the 2.5 A budget
// allows for the servos found, max 170), then puts the settings back and turns torque off.
bool sweep(int times) {
  static constexpr float kSweepSpeed = 360.0f;
  static constexpr float kSweepDeg = 170.0f;
  scan();
  if (g_found_n == 0) return false;
  if (g_found_n > kMaxSync) {
    Serial.printf("ERR sweep handles at most %d servos\n", kMaxSync);
    return false;
  }
  const float saved_speed = g_speed_deg_s, saved_limit = g_limit_deg;
  const uint16_t saved_torque = g_torque;
  const float budget_units = kSyncCurrentBudgetMa / (g_found_n * kCurrentMaPerUnit);
  g_speed_deg_s = kSweepSpeed;
  g_limit_deg = kSweepDeg;
  g_torque = budget_units >= kMaxTorque ? kMaxTorque : static_cast<uint16_t>(budget_units);
  Serial.printf("SWEEP %d x, %d servos, +-%.0f deg at %.0f deg/s, torque %u (press Enter to stop)\n",
                times, g_found_n, kSweepDeg, kSweepSpeed, g_torque);
  if (saved_limit < kSweepDeg) Serial.printf("  (sweep ignores your limit +-%.0f deg)\n", saved_limit);
  bool ok = moveAll(0, false);
  for (int i = 0; ok && i < times; ++i) {
    Serial.printf("-- round %d of %d\n", i + 1, times);
    ok = moveAll(kSweepDeg, false) && moveAll(-kSweepDeg, false);
  }
  if (ok) ok = moveAll(0, false);
  g_speed_deg_s = saved_speed;
  g_limit_deg = saved_limit;
  g_torque = saved_torque;
  allOff();
  Serial.println(ok ? "SWEEP done, torque off" : "SWEEP aborted, torque off");
  return ok;
}

// ---- spin: whole turns in wheel mode (mode 1 = constant speed) ----
// Mode (33) sits in the EEPROM area. spin makes sure EEPROM is locked first (55 = 1), so mode 1 is
// only held in RAM and a power cycle brings mode 0 back. spin also writes mode 0 back itself, with
// torque off, at the end and on every abort. The ESP32 counts the turns from the position feedback.
constexpr float kSpinSpeedDegS = 360.0f;
constexpr int kTicksPerTurn = 4096;

// Turns every servo off and puts `ids` back in position mode (0).
// Mode 0 is written only once torque is confirmed off (read back), so a servo never becomes a
// position servo with torque on and stale goal registers.
void spinRestore(const uint8_t* ids, int n) {
  allOff();
  for (int i = 0; i < n; ++i) {
    const uint8_t id = ids[i];
    bool off = false;
    for (int k = 0; k < 3 && !off; ++k) {
      uint8_t en = 1;
      off = torque(id, false) && g_bus.read(id, hreg::kTorqueEnable, &en, 1) && en == 0;
    }
    if (!off) {
      Serial.printf("ERR ID %u: torque off NOT confirmed. Unplug the servo power now!\n", id);
      continue;
    }
    if (!g_bus.writeByte(id, hreg::kMode, 0))
      Serial.printf("WARN ID %u: could not set mode 0 again. Power-cycle the servos to reset it.\n", id);
  }
}

void fillSpinBlock(uint8_t* d, int pos, int speed_signed) {
  const uint16_t mag = static_cast<uint16_t>(abs(speed_signed));
  const uint16_t s = speed_signed < 0 ? static_cast<uint16_t>(mag | 0x8000) : mag;  // bit 15 = reverse
  if (pos < 0) pos = 0;
  if (pos > 4095) pos = 4095;  // ignored in mode 1, kept valid anyway
  d[0] = kAccel;
  d[1] = static_cast<uint8_t>(pos & 0xFF);
  d[2] = static_cast<uint8_t>(pos >> 8);
  d[3] = static_cast<uint8_t>(g_torque & 0xFF);
  d[4] = static_cast<uint8_t>(g_torque >> 8);
  d[5] = static_cast<uint8_t>(s & 0xFF);
  d[6] = static_cast<uint8_t>(s >> 8);
}

// Turns servos `ids` (n <= kMaxSync, already in wheel mode with torque on) `dir` (+1 / -1) by `target`
// ticks at `units` speed, together.
struct LegState {
  int last[kMaxSync];
  int travel[kMaxSync];  // ticks turned in the commanded direction
  bool started = false;  // speed command sent
};

void legSample(const uint8_t* ids, int n, int dir, LegState& st) {
  for (int i = 0; i < n; ++i) {
    Feedback fb;
    if (!readFeedback(ids[i], fb)) continue;
    int delta = fb.pos - st.last[i];  // unwrap the 0/4095 seam
    if (delta > kTicksPerTurn / 2) delta -= kTicksPerTurn;
    if (delta < -kTicksPerTurn / 2) delta += kTicksPerTurn;
    st.last[i] = fb.pos;
    st.travel[i] += delta * dir;
  }
}

bool spinLegRun(const uint8_t* ids, int n, int dir, int target, uint16_t units, LegState& st);

// Runs one leg and always reports how far each servo turned (also after an abort: then torque goes
// off first and the coasting is counted for 0.6 s), so a UI can keep an exact running total.
bool spinLeg(const uint8_t* ids, int n, int dir, int target, uint16_t units) {
  if (n < 1 || n > kMaxSync) return false;
  LegState st;
  memset(st.travel, 0, sizeof(st.travel));
  const bool ok = spinLegRun(ids, n, dir, target, units, st);
  if (!st.started) return ok;
  if (!ok) {
    broadcastTorqueOff();
    for (uint32_t t0 = millis(); millis() - t0 < 600;) {
      legSample(ids, n, dir, st);
      delay(15);
    }
  }
  for (int i = 0; i < n; ++i)
    Serial.printf("  ID %u turned %.1f deg (%.2f turns)%s\n", ids[i], dir * st.travel[i] / kTicksPerDeg,
                  dir * static_cast<float>(st.travel[i]) / kTicksPerTurn, ok ? "" : " (aborted)");
  return ok;
}

bool spinLegRun(const uint8_t* ids, int n, int dir, int target, uint16_t units, LegState& st) {
  int* last = st.last;
  int* travel = st.travel;
  int low_count[kMaxSync] = {}, still[kMaxSync] = {};
  int check_travel[kMaxSync] = {};  // travel at the last progress check
  uint32_t stall_since[kMaxSync] = {}, last_sample[kMaxSync];
  bool braking[kMaxSync] = {};
  uint8_t data[kMaxSync * 7];
  for (int i = 0; i < n; ++i) {
    Feedback fb;
    if (!readFeedback(ids[i], fb)) {
      Serial.printf("ERR ID %u does not answer\n", ids[i]);
      return false;
    }
    last[i] = fb.pos;
    last_sample[i] = millis();
    fillSpinBlock(data + 7 * i, fb.pos, dir * static_cast<int>(units));
  }
  uint8_t pkt[scs::kMaxPacket];
  const size_t len = scs::buildSyncWrite(pkt, hreg::kAcc, 7, ids, data, n);
  if (len == 0) return false;
  g_port.clearInput();
  g_port.write(pkt, len);  // all start together
  st.started = true;
  // Stop early by the braking distance v^2 / 2a (acc unit = 100 ticks/s^2).
  const float v = units * kTicksPerSecPerSpeedUnit;
  const int brake = static_cast<int>(v * v / (2.0f * kAccel * 100.0f));
  // While driving, the count must grow by at least 1/8 of the cruise distance per 0.5 s.
  const int min_progress = max(50, static_cast<int>(v * 0.5f / 8.0f));
  const uint32_t timeout_ms = 3000 + static_cast<uint32_t>(2000.0f * target / v);
  const uint32_t start = millis();
  uint32_t last_print = 0, last_check = start;
  while (millis() - start < timeout_ms) {
    if (Serial.available()) return false;
    const bool print = millis() - last_print >= 100;
    if (print) last_print = millis();
    // Progress check every 0.5 s, the first one after 1 s (the servo needs up to ~0.8 s to reach speed).
    const bool check = millis() - start >= 1000 && millis() - last_check >= 500;
    if (check) last_check = millis();
    int done = 0;
    for (int i = 0; i < n; ++i) {
      const uint8_t id = ids[i];
      Feedback fb;
      if (!readFeedback(id, fb)) {
        Serial.printf("ERR ID %u stopped answering\n", id);
        return false;
      }
      // Turn counting needs a sample at least every half turn: refuse gaps over 250 ms.
      const uint32_t now = millis();
      if (now - last_sample[i] > 250) {
        Serial.printf("ERR ID %u: %lu ms between readings, turn count unreliable\n", id,
                      static_cast<unsigned long>(now - last_sample[i]));
        return false;
      }
      last_sample[i] = now;
      if (!sampleOk(id, fb, low_count[i], stall_since[i])) return false;
      int delta = fb.pos - last[i];  // unwrap the 0/4095 seam
      if (delta > kTicksPerTurn / 2) delta -= kTicksPerTurn;
      if (delta < -kTicksPerTurn / 2) delta += kTicksPerTurn;
      last[i] = fb.pos;
      travel[i] += delta * dir;
      if (travel[i] < -512) {
        Serial.printf("ERR ID %u turns the wrong way (count goes down)\n", id);
        return false;
      }
      if (check && !braking[i]) {
        if (travel[i] - check_travel[i] < min_progress) {
          printFeedback(id, fb);
          Serial.printf("ERR ID %u: turn count not going up (blocked, or position not updating)\n", id);
          return false;
        }
        check_travel[i] = travel[i];
      }
      if (!braking[i] && travel[i] >= target - brake) {
        fillSpinBlock(data, fb.pos, 0);
        if (!g_bus.write(id, hreg::kAcc, data, 7)) {
          Serial.printf("ERR ID %u: stop not acknowledged\n", id);
          return false;
        }
        braking[i] = true;
      }
      if (print) {
        Serial.printf("  turned %6.0f deg", travel[i] / kTicksPerDeg);
        printFeedback(id, fb);
      }
      still[i] = (braking[i] && abs(fb.speed) <= 1) ? still[i] + 1 : 0;
      if (still[i] >= 3) ++done;
    }
    if (done == n) return true;
    delay(10);
  }
  Serial.println("ERR turn not finished in time (blocked? too little torque?)");
  return false;
}

// Checks servos `ids` (mode 0, EEPROM locked), then all torque off, sets torque to the most the 2.5 A
// budget allows for n servos (caller restores g_torque), and puts each one in wheel mode with
// speed 0 and torque on. `switched` = how many of `ids` may be in mode 1; the caller
// must always call spinRestore(ids, switched).
bool wheelSetup(const uint8_t* ids, int n, int& switched) {
  switched = 0;
  if (n < 1 || n > kMaxSync) {
    Serial.printf("ERR wheel mode handles 1..%d servos\n", kMaxSync);
    return false;
  }
  for (int i = 0; i < n; ++i) {
    const uint8_t id = ids[i];
    uint8_t mode = 0xFF, lock = 0xFF;
    if (!g_bus.read(id, hreg::kMode, &mode, 1) || !g_bus.read(id, hreg::kLock, &lock, 1)) {
      Serial.printf("ERR ID %u does not answer\n", id);
      return false;
    }
    if (mode != 0) {
      Serial.printf("ERR ID %u is in mode %u, not 0. Not touching it.%s\n", id, mode,
                    mode == 1 ? " (Left in wheel mode by a reset during spin? Power-cycle the servos.)" : "");
      return false;
    }
    if (lock != 1 && !g_bus.writeByte(id, hreg::kLock, 1)) {  // keep mode 1 out of EEPROM
      Serial.printf("ERR ID %u: could not lock EEPROM\n", id);
      return false;
    }
  }
  const float budget_units = kSyncCurrentBudgetMa / (n * kCurrentMaPerUnit);
  g_torque = budget_units >= kMaxTorque ? kMaxTorque : static_cast<uint16_t>(budget_units);
  allOff();  // every servo limp first; only `ids` get torque again
  for (int i = 0; i < n; ++i) {
    const uint8_t id = ids[i];
    Feedback fb;
    uint8_t mode = 0xFF;
    // Read the mode back: if the servo ignored the write (still mode 0), a goal block with speed 0
    // would mean "go there at full speed", so never turn torque on then.
    if (!readFeedback(id, fb)) {
      Serial.printf("ERR ID %u does not answer\n", id);
      return false;
    }
    switched = i + 1;  // the mode write below may land even if its reply is lost
    if (!g_bus.writeByte(id, hreg::kMode, 1) || !g_bus.read(id, hreg::kMode, &mode, 1)) {
      Serial.printf("ERR ID %u: could not enter wheel mode\n", id);
      return false;
    }
    switched = i + 1;  // from here on this servo may be in mode 1: restore it
    if (mode != 1) {
      Serial.printf("ERR ID %u did not switch to wheel mode (reads mode %u). Not turning.\n", id, mode);
      return false;
    }
    uint8_t d[7];
    fillSpinBlock(d, fb.pos, 0);  // goal = where it is, speed 0, before torque on
    if (!g_bus.write(id, hreg::kAcc, d, 7) || !torque(id, true)) {
      Serial.printf("ERR ID %u: could not enter wheel mode\n", id);
      return false;
    }
  }
  return true;
}

// spin [turns]: all servos together turn `turns` full turns forward, then the same back, at 360 deg/s.
bool spin(int turns) {
  scan();
  if (g_found_n == 0) return false;
  if (g_found_n > kMaxSync) {
    Serial.printf("ERR spin handles at most %d servos\n", kMaxSync);
    return false;
  }
  const uint16_t saved_torque = g_torque;
  const uint16_t units = static_cast<uint16_t>(lroundf(kSpinSpeedDegS * kTicksPerDeg / kTicksPerSecPerSpeedUnit));
  Serial.printf("SPIN %d turns forward, then back, %d servos at %.0f deg/s (press Enter to stop)\n",
                turns, g_found_n, kSpinSpeedDegS);
  Serial.println("  Horns turn all the way round: nothing attached, wires clear!");
  int switched = 0;
  bool ok = wheelSetup(g_found, g_found_n, switched);
  if (ok) Serial.printf("  torque %u\n", g_torque);
  const int target = turns * kTicksPerTurn;
  if (ok) {
    Serial.println("-- forward");
    ok = spinLeg(g_found, g_found_n, +1, target, units);
  }
  if (ok) {
    delay(300);
    Serial.println("-- back");
    ok = spinLeg(g_found, g_found_n, -1, target, units);
  }
  g_torque = saved_torque;
  spinRestore(g_found, switched);
  Serial.println(ok ? "SPIN done, torque off, back in position mode" : "SPIN aborted, torque off, back in position mode");
  return ok;
}

// turn <id|all> <deg>: turn by `deg` (10..1800 either way, up to 5 turns) in wheel mode, at the set
// speed (short turns go slower so they can stop in time), then torque off and back in position mode.
bool turnBy(int which, float deg) {  // which = ID, or -1 for all found servos
  if (fabsf(deg) < 10.0f || fabsf(deg) > 1800.0f) {
    Serial.println("ERR turn: 10..1800 deg either way (for small moves use `move`)");
    return false;
  }
  uint8_t ids[kMaxSync];
  int n = 0;
  if (which < 0) {
    scan();
    if (g_found_n == 0) return false;
    if (g_found_n > kMaxSync) {
      Serial.printf("ERR turn all handles at most %d servos\n", kMaxSync);
      return false;
    }
    for (int i = 0; i < g_found_n; ++i) ids[n++] = g_found[i];
  } else {
    if (!g_bus.ping(static_cast<uint8_t>(which))) {
      Serial.printf("ERR ID %d does not answer\n", which);
      return false;
    }
    ids[n++] = static_cast<uint8_t>(which);
  }
  const int target = static_cast<int>(lroundf(fabsf(deg) * kTicksPerDeg));
  // Speed: the set speed, but low enough to brake within half the distance (v^2 / a <= target).
  const float v_max = sqrtf(static_cast<float>(kAccel) * 100.0f * target);
  const float v = min(g_speed_deg_s * kTicksPerDeg, v_max);
  uint16_t units = static_cast<uint16_t>(v / kTicksPerSecPerSpeedUnit);
  if (units < 5) units = 5;
  const uint16_t saved_torque = g_torque;
  Serial.printf("TURN %s by %.0f deg at %.0f deg/s (press Enter to stop)\n", which < 0 ? "all" : "one", deg,
                units * kTicksPerSecPerSpeedUnit / kTicksPerDeg);
  int switched = 0;
  bool ok = wheelSetup(ids, n, switched);
  if (ok) ok = spinLeg(ids, n, deg > 0 ? +1 : -1, target, units);
  g_torque = saved_torque;
  spinRestore(ids, switched);
  Serial.println(ok ? "TURN done, torque off, back in position mode" : "TURN aborted, torque off, back in position mode");
  return ok;
}

void scan() {
  Serial.println("Scanning IDs 0..253 ...");
  g_found_n = 0;
  for (int id = 0; id <= 253; ++id) {
    if (!g_bus.ping(static_cast<uint8_t>(id))) continue;
    g_found[g_found_n++] = static_cast<uint8_t>(id);
    uint8_t m[2] = {0, 0};
    uint8_t mode = 0xFF;
    g_bus.read(id, hreg::kModel, m, 2);
    g_bus.read(id, hreg::kMode, &mode, 1);
    Serial.printf("  found ID %3d  model %u  mode %u\n", id, le16(m), mode);
  }
  if (g_found_n == 0) {
    Serial.println("No servo answered. Check: servo power on, GND shared, TX/RX (try swapping 17/18),");
    Serial.println("URT board switched to TTL/MCU mode, servo plugged into a TTL port.");
  } else {
    Serial.printf("%d servo(s) found.%s\n", g_found_n,
                  g_found_n == 1 ? "" : " Several on the bus: each must have its own ID.");
  }
}

void info(uint8_t id) {
  uint8_t m[2] = {0}, b[1] = {0}, lo[2] = {0}, hi[2] = {0}, ofs[2] = {0}, mode[1] = {0}, en[1] = {0};
  if (!g_bus.read(id, hreg::kModel, m, 2)) {
    Serial.printf("ERR ID %u does not answer\n", id);
    return;
  }
  g_bus.read(id, hreg::kBaud, b, 1);
  g_bus.read(id, hreg::kMinAngle, lo, 2);
  g_bus.read(id, hreg::kMaxAngle, hi, 2);
  g_bus.read(id, hreg::kOffset, ofs, 2);
  g_bus.read(id, hreg::kMode, mode, 1);
  g_bus.read(id, hreg::kTorqueEnable, en, 1);
  Serial.printf("ID %u: model %u, baud code %u (0 = 1 Mbps), angle limits %u..%u, offset %d, mode %u, torque %s\n",
                id, le16(m), b[0], le16(lo), le16(hi), signMag(le16(ofs), 11), mode[0],
                en[0] ? "ON" : "off");
  Feedback fb;
  if (readFeedback(id, fb)) printFeedback(id, fb);
}

void changeId(uint8_t from, uint8_t to) {
  if (from == to) return (void)Serial.println("ERR same ID");
  if (!g_bus.ping(from)) return (void)Serial.printf("ERR ID %u does not answer\n", from);
  if (g_bus.ping(to)) return (void)Serial.printf("ERR ID %u is already on the bus\n", to);
  torque(from, false);
  if (!g_bus.writeByte(from, hreg::kLock, 0)) return (void)Serial.println("ERR unlock failed");
  g_bus.writeByte(from, hreg::kId, to);  // the ack may come under either ID: check by ping below
  delay(20);
  g_bus.writeByte(to, hreg::kLock, 1);    // always lock again, under the new ID
  g_bus.writeByte(from, hreg::kLock, 1);  // (and the old one, in case the ID did not change)
  g_goal[from] = -1;
  if (g_bus.ping(to)) {
    Serial.printf("OK ID %u is now ID %u (saved). Label the servo!\n", from, to);
    g_goal[to] = -1;
  } else {
    Serial.println("ERR ID change failed. Run scan to see where it is.");
  }
}

void setLimits(uint8_t id, long lo, long hi) {
  if (lo < 0 || hi > 4095 || lo >= hi) return (void)Serial.println("ERR need 0 <= min < max <= 4095");
  if (!g_bus.ping(id)) return (void)Serial.printf("ERR ID %u does not answer\n", id);
  torque(id, false);
  g_goal[id] = -1;
  const uint8_t d[4] = {static_cast<uint8_t>(lo & 0xFF), static_cast<uint8_t>(lo >> 8),
                        static_cast<uint8_t>(hi & 0xFF), static_cast<uint8_t>(hi >> 8)};
  if (!g_bus.writeByte(id, hreg::kLock, 0)) return (void)Serial.println("ERR unlock failed");
  const bool ok = g_bus.write(id, hreg::kMinAngle, d, sizeof(d));
  delay(20);
  g_bus.writeByte(id, hreg::kLock, 1);  // always lock again
  uint8_t rl[2] = {0, 0}, rh[2] = {0, 0};
  if (ok && g_bus.read(id, hreg::kMinAngle, rl, 2) && g_bus.read(id, hreg::kMaxAngle, rh, 2) &&
      le16(rl) == lo && le16(rh) == hi) {
    Serial.printf("OK ID %u angle limits %ld..%ld (saved)\n", id, lo, hi);
  } else {
    Serial.printf("ERR limits not confirmed (read back %u..%u)\n", le16(rl), le16(rh));
  }
}

bool test(uint8_t id) {
  static const float kSteps[] = {0, 45, -45, 90, -90, 0};
  Serial.printf("TEST ID %u (press Enter to stop: torque off)\n", id);
  for (float deg : kSteps) {
    if (!moveTo(id, deg, true)) {
      Serial.println("TEST aborted");
      return false;
    }
    delay(300);
  }
  torque(id, false);
  g_goal[id] = -1;
  Serial.printf("TEST ID %u done, torque off\n", id);
  return true;
}

void watch(uint8_t id) {
  Serial.println("Watching (Enter to stop). Turn the horn by hand with torque off to see the position.");
  while (!Serial.available()) {
    Feedback fb;
    if (readFeedback(id, fb)) printFeedback(id, fb);
    else Serial.printf("  ID %u: no answer\n", id);
    delay(100);
  }
}

void help() {
  Serial.println(
      "HLS3606M bench test. Commands:\n"
      "  scan | info <id> | id <old> <new> | limits <id> <min> <max> | on <id> | off [id]\n"
      "  move <id> <deg> | jog <id> <deg> | all <deg> | pose <deg|x>.. | fb | sweep [1..5] | spin [1..5] | turn <id|all> <deg> | test <id|all|sync> | watch <id>\n"
      "  speed <deg/s> | torque <1..170> | vmin <V> | limit <deg> | help");
  Serial.printf("Now: speed %.0f deg/s, torque %u, vmin %.2f V, limit +-%.0f deg. Bus: TX GPIO %d, RX GPIO %d, %lu baud.\n",
                g_speed_deg_s, g_torque, g_min_volts, g_limit_deg, kTxPin, kRxPin, kBusBaud);
}

bool argId(const char* s, uint8_t& id) {
  if (!s) return false;
  char* end;
  const long v = strtol(s, &end, 10);
  if (*end || !validId(v)) return false;
  id = static_cast<uint8_t>(v);
  return true;
}

bool argFloat(const char* s, float& v) {
  if (!s) return false;
  char* end;
  v = strtof(s, &end);
  return end != s && *end == '\0' && isfinite(v);
}

void handle(char* line) {
  const char* cmd = strtok(line, " \t");
  if (!cmd) return;
  const char* a = strtok(nullptr, " \t");
  const char* b = strtok(nullptr, " \t");
  uint8_t id = 0, id2 = 0;
  float v = 0;

  if (!strcmp(cmd, "help")) help();
  else if (!strcmp(cmd, "scan")) scan();
  else if (!strcmp(cmd, "info") && argId(a, id)) info(id);
  else if (!strcmp(cmd, "id") && argId(a, id) && argId(b, id2)) changeId(id, id2);
  else if (!strcmp(cmd, "limits") && argId(a, id) && b) {
    const char* c = strtok(nullptr, " \t");
    char *e1, *e2;
    const long lo = strtol(b, &e1, 10);
    const long hi = c ? strtol(c, &e2, 10) : -1;
    if (!c || *e1 || *e2) return (void)Serial.println("ERR usage: limits <id> <min> <max>");
    setLimits(id, lo, hi);
  } else if (!strcmp(cmd, "on") && argId(a, id)) Serial.println(holdHere(id) ? "OK torque on" : "ERR");
  else if (!strcmp(cmd, "off") && !a) allOff();
  else if (!strcmp(cmd, "off") && argId(a, id)) {
    Serial.println(torque(id, false) ? "OK torque off" : "ERR no answer");  // jog re-reads the horn
    g_goal[id] = -1;
  } else if (!strcmp(cmd, "move") && argId(a, id) && argFloat(b, v)) moveTo(id, v, true);
  else if (!strcmp(cmd, "jog") && argId(a, id) && argFloat(b, v)) {
    uint8_t en = 0;
    if (!g_bus.read(id, hreg::kTorqueEnable, &en, 1)) return (void)Serial.println("ERR no answer");
    if ((!en || g_goal[id] < 0) && !holdHere(id)) return (void)Serial.println("ERR");
    moveTo(id, ticksToDeg(g_goal[id]) + v, true);
  } else if (!strcmp(cmd, "test") && a && !strcmp(a, "all")) {
    scan();
    for (int i = 0; i < g_found_n; ++i) {
      if (!test(g_found[i]) || Serial.available()) break;
    }
  } else if (!strcmp(cmd, "test") && a && !strcmp(a, "sync")) testSync();
  else if (!strcmp(cmd, "all") && argFloat(a, v)) moveAll(v, true);
  else if (!strcmp(cmd, "fb") && !a) compactFeedback();
  else if (!strcmp(cmd, "pose") && a) {
    // pose <deg|x> [deg|x] [deg|x]: one angle per found servo, in ID order; x = leave it alone.
    const char* args[kMaxSync] = {a, b, strtok(nullptr, " \t")};
    if (g_found_n == 0) scan();
    float degs[kMaxSync];
    bool good = g_found_n > 0 && g_found_n <= kMaxSync;
    for (int i = 0; good && i < kMaxSync; ++i) {
      if (i >= g_found_n) {
        good = args[i] == nullptr;  // no more angles than servos
      } else if (args[i] && !strcmp(args[i], "x")) {
        degs[i] = NAN;
      } else {
        good = argFloat(args[i], degs[i]);
      }
    }
    if (g_found_n > kMaxSync) Serial.printf("ERR pose handles at most %d servos\n", kMaxSync);
    else if (good && !strtok(nullptr, " \t")) movePose(degs);
    else Serial.printf("ERR usage: pose <deg|x> ... one per servo (%d found: scan first)\n", g_found_n);
  }
  else if (!strcmp(cmd, "turn") && a && b && argFloat(b, v)) {
    if (!strcmp(a, "all")) turnBy(-1, v);
    else if (argId(a, id)) turnBy(id, v);
    else Serial.println("ERR usage: turn <id|all> <deg>");
  }
  else if (!strcmp(cmd, "spin") && !a) spin(2);
  else if (!strcmp(cmd, "spin") && argFloat(a, v) && v >= 1 && v <= 5) spin(static_cast<int>(v));
  else if (!strcmp(cmd, "sweep") && !a) sweep(2);
  else if (!strcmp(cmd, "sweep") && argFloat(a, v) && v >= 1 && v <= 5) sweep(static_cast<int>(v));
  else if (!strcmp(cmd, "test") && argId(a, id)) test(id);
  else if (!strcmp(cmd, "watch") && argId(a, id)) watch(id);
  else if (!strcmp(cmd, "speed") && argFloat(a, v) && v >= 5 && v <= 360) {
    g_speed_deg_s = v;
    Serial.printf("OK speed %.0f deg/s\n", v);
  } else if (!strcmp(cmd, "torque") && argFloat(a, v) && v >= 1 && v <= kMaxTorque) {
    g_torque = static_cast<uint16_t>(v);
    Serial.printf("OK torque %u (used from the next move)\n", g_torque);
  } else if (!strcmp(cmd, "vmin") && argFloat(a, v) && v >= 4.2f && v <= 5.5f) {
    g_min_volts = v;
    Serial.printf("OK abort below %.2f V\n", v);
  } else if (!strcmp(cmd, "limit") && argFloat(a, v) && v >= 5 && v <= 170) {
    g_limit_deg = v;
    Serial.printf("OK limit +-%.0f deg\n", v);
  } else Serial.println("ERR unknown command or bad argument (type help)");
}

constexpr size_t kLineMax = 64;
char g_line[kLineMax];
size_t g_len = 0;

}  // namespace

void setup() {
  // Only the bus UART is touched. No servo moves until a command.
  Serial.begin(921600);
  g_port.begin(kBusBaud, kRxPin, kTxPin);
  memset(g_goal, 0xFF, sizeof(g_goal));  // all -1
  delay(200);
  broadcastTorqueOff();  // in case a servo kept torque (or wheel speed) from an earlier session
  const uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);
  Serial.println("\n=== Tendra HLS3606M bench test ===");
  help();
  Serial.println("READY");
}

void loop() {
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      g_line[g_len] = '\0';
      for (size_t i = 0; i < g_len; ++i) g_line[i] = static_cast<char>(tolower(g_line[i]));
      if (g_len) handle(g_line);
      Serial.println("READY");  // the UI board waits for this before sending the next command
      g_len = 0;
      while (Serial.available() && (Serial.peek() == '\n' || Serial.peek() == '\r')) Serial.read();
    } else if (g_len < kLineMax - 1) {
      g_line[g_len++] = c;
    }
  }
}
