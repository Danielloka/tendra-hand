// PC-side unit tests for the V1 HLS hand firmware (no ESP32, no servos needed):
//   hls_protocol.h, servo_ramp.h, ScsBus (packets, echo), HlsServo (boot safety, torque-on without
//   a jump, clamping, faults, derating), HlsHand (schedule, watchdog, supply, current budget,
//   calibration blob) and the text commands, all against a fake bus of HLS servos.
//
// Run from firmware/ (uses a throwaway C++ compiler from the ziglang Python package):
//   uvx --from ziglang python -m ziglang c++ -std=c++17 -O2 -Wall -Wextra -Isrc -Iinclude test/host/test_hls.cpp src/scs_bus.cpp src/hand_v1/hls_servo.cpp src/hand_v1/hand.cpp src/hand_v1/commands.cpp -o .pio/test_hls.exe && .pio/test_hls.exe
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include "hand_v1/cal_store.h"
#include "hand_v1/commands.h"
#include "hand_v1/hand.h"
#include "hand_v1/hls_servo.h"
#include "hls_protocol.h"
#include "scs_bus.h"
#include "scs_protocol.h"
#include "servo_ramp.h"

namespace {

int g_failures = 0;
int g_checks = 0;

#define CHECK(cond)                                                 \
  do {                                                              \
    ++g_checks;                                                     \
    if (!(cond)) {                                                  \
      ++g_failures;                                                 \
      std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
    }                                                               \
  } while (0)

// ---------------------------------------------------------------------------------------------
// A fake bus of HLS servos: little-endian register files that answer PING, READ, WRITE and
// SYNC WRITE. A servo in position mode with torque on jumps to its goal (good enough here).

struct FakeServo {
  uint8_t mem[90] = {};
  uint8_t error = 0;        // status error byte sent in every reply
  bool present = true;      // false: never answers (unplugged)
  bool follow = true;       // false: holds still whatever the goal (blocked / yielding)
  int goal_writes = 0;      // writes touching the goal position
  int torque_on_writes = 0;
  int eeprom_writes = 0;
  std::vector<int> torque_trace;  // every value written to the torque limit (addr 44)

  FakeServo() {
    mem[hls::reg::kMode] = 0;
    hls::put16(mem + hls::reg::kMinAngle, 0);
    hls::put16(mem + hls::reg::kMaxAngle, 4095);
    mem[hls::reg::kLock] = 1;
    hls::put16(mem + hls::reg::kPresentPosition, 2048);
    mem[hls::reg::kPresentVoltage] = 50;
    mem[hls::reg::kPresentTemp] = 30;
  }
  int pos() const { return hls::get16(mem + hls::reg::kPresentPosition); }
  void setPos(int p) { hls::put16(mem + hls::reg::kPresentPosition, static_cast<uint16_t>(p)); }
  int goal() const { return hls::get16(mem + hls::reg::kGoalPosition); }
  int torqueLimit() const { return hls::get16(mem + hls::reg::kGoalTorque); }
  bool torque() const { return mem[hls::reg::kTorqueEnable] != 0; }
  void setCurrent(float ma) {
    const int u = static_cast<int>(std::fabs(ma) / hls::kMaPerTorqueUnit);
    hls::put16(mem + hls::reg::kPresentCurrent, static_cast<uint16_t>(u | (ma < 0 ? 0x8000 : 0)));
  }
};

class FakeBus : public ScsPort {
 public:
  bool echo = false;
  std::map<uint8_t, FakeServo> servos;
  std::vector<std::vector<uint8_t>> sent;  // every packet the master wrote

  void write(const uint8_t* data, size_t n) override {
    sent.emplace_back(data, data + n);
    if (echo) rx.insert(rx.end(), data, data + n);
    scs::Parser p;  // instruction packets have the same framing as status packets
    for (size_t i = 0; i < n; ++i) {
      if (p.feed(data[i])) handle(p);
    }
  }
  int read() override {
    if (rx.empty()) return -1;
    const int c = rx.front();
    rx.pop_front();
    return c;
  }
  void clearInput() override { rx.clear(); }
  uint32_t micros() override { return t_us += 5; }  // time passes as the master polls

  // Packets that wrote register `addr` of servo `id` (directly or by sync write), in order.
  int countWrites(uint8_t instr) const {
    int k = 0;
    for (const auto& p : sent) k += p.size() > 4 && p[4] == instr;
    return k;
  }

  std::deque<uint8_t> rx;
  uint32_t t_us = 0;

 private:
  void reply(uint8_t id, const FakeServo& s, const uint8_t* data, size_t n) {
    uint8_t pkt[scs::kMaxPacket];
    const size_t len = scs::buildPacket(pkt, id, s.error, data, n);
    rx.insert(rx.end(), pkt, pkt + len);
  }
  void writeMem(FakeServo& s, uint8_t addr, const uint8_t* d, size_t n) {
    const bool eeprom = addr < 40 && addr != hls::reg::kLock;
    if (eeprom && s.mem[hls::reg::kLock] != 0) return;  // locked EEPROM: ignored (like the real one)
    if (eeprom) ++s.eeprom_writes;
    for (size_t i = 0; i < n; ++i) s.mem[addr + i] = d[i];
    if (addr <= hls::reg::kGoalPosition && addr + n > hls::reg::kGoalPosition) ++s.goal_writes;
    if (addr <= hls::reg::kGoalTorque && addr + n > hls::reg::kGoalTorque) s.torque_trace.push_back(s.torqueLimit());
    if (addr == hls::reg::kTorqueEnable && d[0]) ++s.torque_on_writes;
    if (s.follow && s.torque() && s.mem[hls::reg::kMode] == 0) s.setPos(s.goal());
  }
  void handle(const scs::Parser& p) {
    const uint8_t id = p.id();
    const uint8_t instr = p.error();
    const uint8_t* prm = p.params();
    if (instr == scs::kInstSyncWrite && id == scs::kBroadcastId) {
      const uint8_t addr = prm[0], len = prm[1];
      for (size_t k = 2; k + len + 1u <= p.paramCount(); k += len + 1u) {
        auto it = servos.find(prm[k]);
        if (it != servos.end() && it->second.present) writeMem(it->second, addr, prm + k + 1, len);
      }
      return;
    }
    if (id == scs::kBroadcastId) {
      if (instr == scs::kInstWrite) {
        for (auto& kv : servos) {
          if (kv.second.present) writeMem(kv.second, prm[0], prm + 1, p.paramCount() - 1);
        }
      }
      return;  // no reply to broadcast
    }
    auto it = servos.find(id);
    if (it == servos.end() || !it->second.present) return;  // nobody home: master times out
    FakeServo& s = it->second;
    switch (instr) {
      case scs::kInstPing:
        reply(id, s, nullptr, 0);
        break;
      case scs::kInstRead:
        reply(id, s, s.mem + prm[0], prm[1]);
        break;
      case scs::kInstWrite:
        if (prm[0] == hls::reg::kId && s.mem[hls::reg::kLock] == 0) {  // ID change: moves the servo
          FakeServo moved = s;
          moved.mem[hls::reg::kId] = prm[1];
          reply(id, s, nullptr, 0);
          servos.erase(it);
          servos[prm[1]] = moved;
          return;
        }
        writeMem(s, prm[0], prm + 1, p.paramCount() - 1);
        reply(id, s, nullptr, 0);
        break;
    }
  }
};

class RamStorage : public CalStorage {
 public:
  bool has = false;
  StoredCal blob{};
  bool load(StoredCal& out) override {
    if (!has) return false;
    out = blob;
    return calValid(out);
  }
  bool save(const StoredCal& in) override {
    blob = in;
    has = true;
    return true;
  }
  bool erase() override {
    has = false;
    return true;
  }
};

class StrOut : public Out {
 public:
  std::string last;
  void write(const char* s) override {
    last = s;
    while (!last.empty() && (last.back() == '\n' || last.back() == '\r')) last.pop_back();
  }
};

bool startsWith(const std::string& s, const char* p) { return s.rfind(p, 0) == 0; }

std::vector<std::string> split(const std::string& s) {
  std::vector<std::string> out;
  size_t i = 0;
  while (i < s.size()) {
    size_t j = s.find(' ', i);
    if (j == std::string::npos) j = s.size();
    if (j > i) out.push_back(s.substr(i, j - i));
    i = j + 1;
  }
  return out;
}

// A whole hand on a fake bus with its own clock, driven like loop() does.
struct Rig {
  FakeBus port;
  ScsBus bus{port, 2000};
  HlsHand* hand = nullptr;
  RamStorage store;
  StrOut out;
  CommandHandler* cmd = nullptr;
  uint32_t now_us = 1000000;

  explicit Rig(std::vector<uint8_t> ids = {1, 2, 3}) {
    for (uint8_t id : ids) port.servos[id] = FakeServo{};
  }
  ~Rig() {
    delete cmd;
    delete hand;
  }
  void boot() {
    hand = new HlsHand(bus);
    cmd = new CommandHandler(*hand, store, out);
    hand->begin(now_us, now_ms());
  }
  uint32_t now_ms() const { return now_us / 1000; }
  // Runs the loop for `ms` milliseconds in 1 ms steps.
  void run(uint32_t ms) {
    for (uint32_t k = 0; k < ms; ++k) {
      now_us += 1000;
      hand->step(now_us, now_ms());
    }
  }
  std::string send(const char* line) {
    char buf[600];
    std::snprintf(buf, sizeof(buf), "%s", line);
    out.last.clear();
    cmd->handleLine(buf, now_ms());
    return out.last;
  }
  FakeServo& servo(uint8_t id) { return port.servos[id]; }
  // Zero + direction for every servo that is on the bus (what the bring-up does), limp.
  void calibrate() {
    char b[32];
    for (auto& kv : port.servos) {
      std::snprintf(b, sizeof(b), "C %u zero", kv.first);
      send(b);
      std::snprintf(b, sizeof(b), "C %u dir 1", kv.first);
      send(b);
    }
  }
};

std::string pAll(float q) {
  std::string s = "P";
  char b[32];
  for (int i = 0; i < kNumJoints; ++i) {
    std::snprintf(b, sizeof(b), " %.4f", q);
    s += b;
  }
  return s;
}

// ---------------------------------------------------------------------------------------------

void testProtocol() {
  std::printf("hls protocol\n");
  uint8_t g[7];
  hls::encodeGoal(g, 100, 3000, 77, 0);
  CHECK(g[0] == 100 && hls::get16(g + 1) == 3000 && hls::get16(g + 3) == 77);
  CHECK(hls::get16(g + 5) == 1);  // speed 0 (= unlimited) is never sent
  hls::encodeGoal(g, 0, 9000, 1, 5);
  CHECK(hls::get16(g + 1) == 4095);  // clamped to the encoder range
  CHECK(hls::maToTorqueUnits(NAN) == 0 && hls::maToTorqueUnits(-5) == 0);
  CHECK(hls::maToTorqueUnits(520) == 80);
  uint8_t d[hls::kStateLen] = {};
  auto at = [&d](uint8_t a) { return d + (a - hls::kStateStart); };
  *at(hls::reg::kTorqueEnable) = 1;
  hls::put16(at(hls::reg::kPresentPosition), 1234);
  hls::put16(at(hls::reg::kPresentSpeed), 0x8000 | 20);
  hls::put16(at(hls::reg::kPresentLoad), 0x0400 | 123);
  *at(hls::reg::kPresentVoltage) = 52;
  *at(hls::reg::kPresentTemp) = 41;
  hls::put16(at(hls::reg::kPresentCurrent), 80);
  const hls::State s = hls::decodeState(d);
  CHECK(s.torque_on && s.position == 1234 && s.speed == -20 && s.load == -123);
  CHECK(std::fabs(s.voltage - 5.2f) < 1e-4f && s.temperature == 41 && std::fabs(s.current_ma - 520) < 1e-3f);
  CHECK(hls::kStateLen == 31);
}

void testRamp() {
  std::printf("servo ramp\n");
  ServoRamp r;
  r.configure(1000, 4000);
  r.reset(2000);
  r.setTarget(3000);
  float v_prev = 0, max_v = 0, max_dv = 0;
  int steps = 0;
  while (r.isMoving() && steps < 10000) {
    r.update(0.001f);
    max_v = std::fmax(max_v, std::fabs(r.velocity()));
    max_dv = std::fmax(max_dv, std::fabs(r.velocity() - v_prev));
    v_prev = r.velocity();
    CHECK(r.position() <= 3000.0f);
    ++steps;
  }
  CHECK(r.position() == 3000.0f && !r.isMoving());
  CHECK(max_v <= 1000.0f + 1e-3f);
  CHECK(max_dv <= 9.0f);  // a * dt = 4 ticks/s per ms; up to 2x on the braking curve and the final stop (~8.5 t/s)
  CHECK(steps > 1000 && steps < 1400);  // 1000 ticks at 1000 t/s plus ramps of 0.25 s

  // A target closer than the braking distance: no instant stop, it passes and comes back.
  r.reset(0);
  r.setTarget(100000);
  for (int i = 0; i < 300; ++i) r.update(0.001f);  // cruising at 1000 t/s
  const float here = r.position();
  r.setTarget(here + 5);  // braking needs 125 ticks
  r.update(0.001f);
  CHECK(r.velocity() > 990.0f);  // still fast after one step: no snap
  float peak = here;
  for (int i = 0; i < 3000 && r.isMoving(); ++i) {
    r.update(0.001f);
    peak = std::fmax(peak, r.position());
  }
  CHECK(!r.isMoving() && std::fabs(r.position() - (here + 5)) < 1e-3f);
  CHECK(peak > here + 100);  // overshot smoothly

  // Garbage is ignored; a stalled loop is not one big jump.
  r.reset(0);
  r.setTarget(NAN);
  CHECK(r.target() == 0.0f);
  r.configure(NAN, -1);
  r.setTarget(1000);
  r.update(5.0f);  // 5 s gap -> treated as 50 ms
  CHECK(r.position() <= 10.0f + 1e-3f);  // 50 ms at most: 200 t/s x 0.05 s
}

void testBus(bool echo) {
  std::printf("bus (echo %s)\n", echo ? "on" : "off");
  FakeBus port;
  port.echo = echo;
  port.servos[1] = FakeServo{};
  port.servos[3] = FakeServo{};
  ScsBus bus(port, 2000);
  CHECK(bus.ping(1) && bus.ping(3));
  CHECK(!bus.ping(2) && bus.timeouts() == 1);
  uint8_t d[2];
  CHECK(bus.read(1, hls::reg::kPresentPosition, d, 2) && hls::get16(d) == 2048);
  CHECK(bus.writeByte(3, hls::reg::kTorqueEnable, 1) && port.servos[3].torque());
  const uint8_t ids[2] = {1, 3};
  uint8_t data[14];
  hls::encodeGoal(data, 10, 100, 50, 20);
  hls::encodeGoal(data + 7, 10, 4000, 60, 20);
  CHECK(bus.syncWrite(hls::reg::kAcc, 7, ids, data, 2));
  CHECK(port.servos[1].goal() == 100 && port.servos[3].goal() == 4000 && port.servos[3].torqueLimit() == 60);
  CHECK(bus.writeByte(scs::kBroadcastId, hls::reg::kTorqueEnable, 0));  // broadcast: no reply expected
  CHECK(!port.servos[3].torque());
}

void testBootSafety() {
  std::printf("boot safety\n");
  Rig rig;
  rig.servo(2).mem[hls::reg::kTorqueEnable] = 1;  // left on by an earlier program
  rig.boot();
  // The very first packet is a broadcast torque-off.
  const auto& first = rig.port.sent.front();
  CHECK(first[2] == scs::kBroadcastId && first[4] == scs::kInstWrite && first[5] == hls::reg::kTorqueEnable &&
        first[6] == 0);
  for (auto& kv : rig.port.servos) {
    CHECK(!kv.second.torque());
    CHECK(kv.second.goal_writes == 0 && kv.second.torque_on_writes == 0);
  }
  rig.run(500);  // half a second of loop: still nothing moves
  for (auto& kv : rig.port.servos) CHECK(kv.second.goal_writes == 0 && !kv.second.torque());
  CHECK(rig.port.countWrites(scs::kInstSyncWrite) == 0);
  for (int i = 0; i < 3; ++i) CHECK(rig.hand->joint(i).online() && rig.hand->joint(i).ready());
  for (int i = 3; i < kNumJoints; ++i) CHECK(!rig.hand->joint(i).online());
}

void testTorqueOnWithoutJump() {
  std::printf("torque on without a jump\n");
  Rig rig;
  rig.boot();
  rig.run(20);
  rig.calibrate();              // zeros at 2048
  rig.servo(1).setPos(2300);  // index_pip resting a bit away from its zero
  rig.run(50);
  CHECK(rig.send("J 1 0.5") == "OK");
  FakeServo& s = rig.servo(1);
  CHECK(s.torque());
  CHECK(s.goal() == 2300);  // holding where it was before torque came on
  CHECK(!s.torque_trace.empty() && s.torque_trace.front() == hls::maToTorqueUnits(kDefaultTorqueMa));
  // Then it ramps: never a big step between two goal frames.
  int last = s.goal(), max_step = 0;
  for (int k = 0; k < 2000; ++k) {
    rig.run(1);
    max_step = std::max(max_step, std::abs(s.goal() - last));
    last = s.goal();
  }
  const long want = 2048 + std::lround(0.5f * 1.2f * hls::kTicksPerRad);
  CHECK(std::abs(s.goal() - want) <= 1);
  CHECK(max_step <= 30);  // 1.5 rad/s x 782 t/rad x 10 ms = ~12 ticks per frame
  CHECK(std::fabs(rig.hand->joint(0).position() - 0.5f) < 0.01f);
}

void testRefusals() {
  std::printf("refusals\n");
  Rig rig;
  hls::put16(rig.servo(3).mem + hls::reg::kMaxAngle, 0);  // factory multi-turn: limits 0..0
  rig.boot();
  rig.run(20);
  // Not calibrated yet: joint moves refused (raw moves are fine).
  CHECK(startsWith(rig.send("J 1 0.1"), "ERR index_pip not calibrated"));
  rig.send("C 1 zero");
  CHECK(startsWith(rig.send("J 1 0.1"), "ERR index_pip direction not confirmed"));
  CHECK(rig.servo(1).goal_writes == 0 && !rig.servo(1).torque());
  rig.calibrate();
  // Offline joints (4..16) and the multi-turn one (3) are reported in the mask, not moved.
  const std::string r = rig.send(pAll(0.1f).c_str());
  const unsigned long mask = 0xFFFFu & ~0x3u;
  CHECK(r == "OK offline " + std::to_string(mask));
  CHECK(!rig.servo(3).torque() && rig.servo(3).goal_writes == 0);
  CHECK(startsWith(rig.send("J 3 0.1"), "ERR index_mcp_abd not set up"));
  CHECK(startsWith(rig.send("J 9 0.1"), "ERR middle_mcp_flex offline"));
  // Strict parsing: nothing reaches a servo.
  CHECK(startsWith(rig.send("J 2 nan"), "ERR"));
  CHECK(startsWith(rig.send("J 2 inf"), "ERR"));
  CHECK(startsWith(rig.send("J 2 1e40"), "ERR"));
  CHECK(startsWith(rig.send("J 2 0.3x"), "ERR"));
  CHECK(startsWith(rig.send("J 0 0.3"), "ERR") && startsWith(rig.send("J 17 0.3"), "ERR"));
  CHECK(startsWith(rig.send("P 0.1 0.2"), "ERR P needs 16"));
  std::string bad = pAll(0.1f);
  bad.replace(bad.size() - 6, 6, "   nan");
  CHECK(startsWith(rig.send(bad.c_str()), "ERR"));
  CHECK(startsWith(rig.send((pAll(0.1f) + " 0.1").c_str()), "ERR"));  // one too many
  CHECK(startsWith(rig.send("PING"), "ERR bad command"));
  CHECK(startsWith(rig.send("T 1 5000"), "ERR") && startsWith(rig.send("V 1 100 1"), "ERR"));
  CHECK(startsWith(rig.send("M 2 nan"), "ERR"));
  // The joint range clamps the target: index_mcp_flex max 90 deg.
  CHECK(rig.send("J 2 3.0") == "OK");
  rig.run(3000);
  long lo, hi;
  rig.hand->joint(1).jointTickRange(lo, hi);
  CHECK(rig.servo(2).goal() == hi);
  // Calibration changes refused while holding.
  CHECK(startsWith(rig.send("C 2 zero"), "ERR index_mcp_flex holds"));
  CHECK(startsWith(rig.send("Z"), "ERR release first"));
  CHECK(startsWith(rig.send("B"), "ERR release first"));
  CHECK(rig.send("R") == "OK");
  CHECK(!rig.servo(2).torque());
}

void testOutsideServoLimits() {
  std::printf("refuses to switch on outside the servo's limits\n");
  Rig rig;
  hls::put16(rig.servo(1).mem + hls::reg::kMinAngle, 1500);
  hls::put16(rig.servo(1).mem + hls::reg::kMaxAngle, 3000);
  rig.boot();
  rig.run(20);
  rig.send("C 1 dir 1");
  rig.servo(1).setPos(3300);  // pushed past the limit by hand
  rig.run(20);
  rig.send("C 1 zero");
  CHECK(startsWith(rig.send("J 1 0.2"), "ERR index_pip outside the servo limits"));
  CHECK(!rig.servo(1).torque() && rig.servo(1).goal_writes == 0);
}

void testFaults() {
  std::printf("faults\n");
  Rig rig;
  rig.boot();
  rig.run(20);
  rig.calibrate();
  CHECK(startsWith(rig.send(pAll(0.2f).c_str()), "OK offline"));
  rig.run(50);
  CHECK(rig.servo(1).torque() && rig.servo(2).torque() && rig.servo(3).torque());

  // Servo 1 resets (brownout): its torque is off although we hold -> RESET fault, stays off.
  rig.servo(1).mem[hls::reg::kTorqueEnable] = 0;
  rig.run(50);
  CHECK(rig.hand->joint(0).faults() & fault::kReset);
  CHECK(!rig.hand->joint(0).torqueOn());
  rig.send(pAll(0.3f).c_str());
  rig.run(20);
  CHECK(!rig.servo(1).torque());  // a fault blocks it until E clear
  std::vector<std::string> e = split(rig.send("E"));
  CHECK(e.size() == 2 + kNumJoints && e[0] == "E" && std::stoi(e[2]) == fault::kReset);

  // Servo 2 reports overheat in its status byte -> SERVO_ERROR, switched off.
  rig.servo(2).error = hls::kErrOverheat;
  rig.run(50);
  CHECK((rig.hand->joint(1).faults() & fault::kServoError) && !rig.servo(2).torque());
  CHECK(rig.hand->joint(1).servoErrorBits() == hls::kErrOverheat);
  rig.servo(2).error = 0;

  // Servo 3 gets hot: derated above 60 C, off at 75 C.
  rig.servo(3).mem[hls::reg::kPresentTemp] = 65;
  rig.run(50);
  const uint16_t full = hls::maToTorqueUnits(kDefaultTorqueMa);
  CHECK(rig.hand->effectiveTorque(2) < full && rig.hand->effectiveTorque(2) > full / 2);
  CHECK(rig.servo(3).torqueLimit() == rig.hand->effectiveTorque(2));  // sent to the servo
  rig.servo(3).mem[hls::reg::kPresentTemp] = 76;
  rig.run(50);
  CHECK((rig.hand->joint(2).faults() & fault::kHot) && !rig.servo(3).torque());

  // E clear: faults gone, joints limp until their next target.
  rig.servo(3).mem[hls::reg::kPresentTemp] = 40;
  rig.run(20);
  CHECK(startsWith(rig.send("E clear"), "OK"));
  CHECK(rig.hand->joint(0).faults() == 0 && !rig.servo(1).torque());
  CHECK(rig.send("J 1 0.1") == "OK" && rig.servo(1).torque());
}

void testLostServo() {
  std::printf("lost servo\n");
  Rig rig;
  rig.boot();
  rig.run(20);
  rig.calibrate();
  CHECK(rig.send("J 2 0.4") == "OK");
  rig.run(100);
  rig.servo(2).present = false;  // cable pulled
  rig.run(100);
  CHECK(!rig.hand->joint(1).online());
  CHECK(rig.hand->joint(1).faults() & fault::kLost);
  rig.servo(2).present = true;  // back, and (in this fake) still holding
  CHECK(rig.servo(2).torque());
  rig.run(1200);  // offline retry is 500 ms
  CHECK(rig.hand->joint(1).online());
  CHECK(!rig.servo(2).torque());  // switched off on reconnect
  CHECK(startsWith(rig.send("J 2 0.1"), "ERR index_mcp_flex fault"));
}

void testWatchdog() {
  std::printf("watchdog\n");
  Rig rig;
  rig.boot();
  rig.run(20);
  rig.calibrate();
  CHECK(rig.send("W 200 500") == "OK");
  CHECK(rig.send("J 1 1.2") == "OK");
  const uint16_t full = hls::maToTorqueUnits(kDefaultTorqueMa);
  rig.run(150);
  CHECK(rig.hand->link() == LinkState::kOk);
  rig.run(200);  // 350 ms quiet: hold, nothing changes
  CHECK(rig.hand->link() == LinkState::kHold && rig.servo(1).torqueLimit() == full);
  CHECK(rig.hand->joint(0).isMoving());  // the move goes on while holding
  rig.run(600);  // > 700 ms quiet: relax
  CHECK(rig.hand->link() == LinkState::kRelax);
  CHECK(rig.servo(1).torqueLimit() <= hls::maToTorqueUnits(kRelaxTorqueMa));
  CHECK(rig.servo(1).torque());  // still holding, gently
  rig.run(1000);
  CHECK(!rig.hand->joint(0).isMoving());  // stopped
  // Polling does not end it (no snap back at full torque) ...
  rig.send("S");
  rig.send("F");
  rig.run(50);
  CHECK(rig.hand->link() == LinkState::kRelax && rig.servo(1).torqueLimit() <= hls::maToTorqueUnits(kRelaxTorqueMa));
  // ... a motion command does, holding where the joint is now (it yielded to 2400 meanwhile).
  rig.servo(1).follow = false;
  rig.servo(1).setPos(2400);
  rig.run(20);
  CHECK(rig.send("X") == "OK");
  rig.run(20);
  CHECK(rig.hand->link() == LinkState::kOk && rig.servo(1).torqueLimit() == full);
  CHECK(rig.servo(1).goal() == 2400);
  rig.servo(1).follow = true;
  CHECK(rig.send("W 0") == "OK");
  rig.run(5000);
  CHECK(rig.hand->link() == LinkState::kOff && rig.servo(1).torqueLimit() == full);
  CHECK(startsWith(rig.send("W 20"), "ERR") && startsWith(rig.send("W 100 -1"), "ERR"));
}

void testSupplyAndBudget() {
  std::printf("supply and current budget\n");
  Rig rig;
  rig.boot();
  rig.run(20);
  rig.calibrate();
  // A limp hand on a sagging supply is no fault.
  for (auto& kv : rig.port.servos) kv.second.mem[hls::reg::kPresentVoltage] = 42;
  rig.run(1000);
  CHECK(rig.hand->systemFaults() == 0);
  for (auto& kv : rig.port.servos) kv.second.mem[hls::reg::kPresentVoltage] = 50;
  rig.run(50);
  rig.send(pAll(0.2f).c_str());
  rig.run(50);
  // Over budget (2.5 A default): torque limits scale down together, and recover afterwards.
  for (auto& kv : rig.port.servos) kv.second.setCurrent(1200);
  rig.run(300);
  CHECK(rig.hand->health().budget_scale < 0.5f);
  CHECK(rig.servo(1).torqueLimit() < hls::maToTorqueUnits(kDefaultTorqueMa) / 2);
  for (auto& kv : rig.port.servos) kv.second.setCurrent(100);
  rig.run(2000);
  CHECK(rig.hand->health().budget_scale == 1.0f);
  // Supply sags while holding: everything off after 300 ms.
  for (auto& kv : rig.port.servos) kv.second.mem[hls::reg::kPresentVoltage] = 42;
  rig.run(150);
  CHECK(rig.hand->systemFaults() == 0 && rig.servo(1).torque());
  rig.run(400);
  CHECK(rig.hand->systemFaults() & sysfault::kSupplyLow);
  for (auto& kv : rig.port.servos) CHECK(!kv.second.torque());
  CHECK(rig.hand->joint(0).faults() & fault::kSupply);
  // Overvoltage (e.g. a 12 V supply plugged in) while holding: off at once.
  for (auto& kv : rig.port.servos) kv.second.mem[hls::reg::kPresentVoltage] = 50;
  rig.run(50);
  rig.send("E clear");
  CHECK(rig.send("J 1 0.1") == "OK");
  for (auto& kv : rig.port.servos) kv.second.mem[hls::reg::kPresentVoltage] = 80;
  rig.run(60);
  CHECK((rig.hand->systemFaults() & sysfault::kSupplyHigh) && !rig.servo(1).torque());
}

void testCalibration() {
  std::printf("calibration\n");
  Rig rig;
  rig.boot();
  rig.servo(1).setPos(2500);
  rig.run(20);
  CHECK(startsWith(rig.send("C 1 zero"), "OK index_pip zero = 2500"));
  CHECK(startsWith(rig.send("C 1 dir -1"), "OK"));
  CHECK(rig.send("T 1 400") == "OK" && rig.send("V 1 2 8") == "OK" && rig.send("G 6000") == "OK");
  CHECK(startsWith(rig.send("C"), "C dirty=1 flash=0 budget=6000 index_pip:2500:-1:782.28:400:3:1:0:4095"));
  CHECK(rig.send("C save") == "OK saved" && rig.store.has);
  CHECK(startsWith(rig.send("C"), "C dirty=0 flash=1"));
  // Defaults, then load back.
  CHECK(startsWith(rig.send("C defaults"), "OK"));
  CHECK(rig.hand->joint(0).cal().zero_ticks == 2048 && !rig.hand->joint(0).cal().invert);
  CHECK(rig.send("C load") == "OK");
  CHECK(rig.hand->joint(0).cal().zero_ticks == 2500 && rig.hand->joint(0).cal().invert);
  CHECK(rig.hand->joint(0).torqueMa() == 400.0f && rig.hand->joint(0).calibrated());
  // The supply budget is not in the blob: a fresh hand loading it keeps its default.
  {
    Rig other;
    other.boot();
    other.store = rig.store;
    CHECK(other.send("C load") == "OK" && other.hand->supplyBudget() == kDefaultSupplyBudgetMa);
  }
  // Position reads in the new frame: at the zero -> 0 rad; dir -1 -> more ticks = opening.
  CHECK(std::fabs(rig.hand->joint(0).position()) < 1e-4f);
  rig.servo(1).setPos(2500 - 782);
  rig.run(20);
  CHECK(std::fabs(rig.hand->joint(0).position() - 1.0f) < 0.01f);
  // A corrupted blob is refused.
  rig.store.blob.joints[0].zero_ticks = 100;  // CRC no longer matches
  CHECK(startsWith(rig.send("C load"), "ERR no valid calibration"));
  CHECK(rig.hand->joint(0).cal().zero_ticks == 2500);
  StoredCal s;
  rig.hand->exportCal(s);
  CHECK(calValid(s));
  s.num_joints = 18;
  s.crc = calCrc(s);
  CHECK(!calValid(s));  // a blob for another hand
  // Z zeroes every online joint, only while limp.
  rig.servo(2).setPos(1900);
  rig.run(20);
  CHECK(startsWith(rig.send("Z"), "OK zeroed 3 joints"));
  CHECK(rig.hand->joint(1).cal().zero_ticks == 1900 && rig.hand->joint(1).cal().zero_set);
}

void testServoSetup() {
  std::printf("servo setup (EEPROM)\n");
  Rig rig;
  FakeServo& s3 = rig.servo(3);
  hls::put16(s3.mem + hls::reg::kMaxAngle, 0);  // factory: multi-turn
  s3.mem[hls::reg::kMode] = 0;
  rig.boot();
  rig.run(20);
  CHECK(!rig.hand->joint(2).setUp());
  CHECK(startsWith(rig.send("C 3 init"), "OK index_mcp_abd is a position servo"));
  CHECK(rig.hand->joint(2).setUp() && hls::get16(s3.mem + hls::reg::kMaxAngle) == 4095);
  CHECK(s3.mem[hls::reg::kLock] == 1);  // locked again
  CHECK(!s3.torque());
  // limits needs a zero, then writes the joint range + margin.
  CHECK(startsWith(rig.send("C 3 limits"), "ERR index_mcp_abd not calibrated"));
  rig.send("C 3 zero");
  rig.send("C 3 dir 1");
  CHECK(startsWith(rig.send("C 3 limits"), "OK index_mcp_abd servo limits"));
  long lo, hi;
  rig.hand->joint(2).jointTickRange(lo, hi);
  CHECK(hls::get16(s3.mem + hls::reg::kMinAngle) == lo - kServoLimitMarginTicks);
  CHECK(hls::get16(s3.mem + hls::reg::kMaxAngle) == hi + kServoLimitMarginTicks);
  // A zero too close to the seam is refused (the range with its margin would cross 0).
  rig.servo(1).setPos(30);
  rig.run(20);
  rig.send("C 1 zero");
  rig.send("C 1 dir 1");
  CHECK(startsWith(rig.send("C 1 limits"), "ERR index_pip range"));
  // A calibrated joint (tendon on?) is never centred.
  CHECK(startsWith(rig.send("C 1 center"), "ERR index_pip has a zero"));
  // center: a normal ramped move to 2048.
  rig.servo(2).setPos(1000);
  rig.run(20);
  CHECK(startsWith(rig.send("C 2 center"), "OK"));
  CHECK(rig.servo(2).goal() == 1000);  // starts where it is
  rig.run(3000);
  CHECK(rig.servo(2).goal() == 2048);
  // ID change: refused while holding, works when limp.
  CHECK(startsWith(rig.send("N 2 7"), "ERR release first"));
  rig.send("R");
  CHECK(startsWith(rig.send("N 2 3"), "ERR new ID is already"));
  CHECK(startsWith(rig.send("N 2 7"), "OK servo 2 is now ID 7"));
  CHECK(rig.port.servos.count(7) == 1 && rig.port.servos.count(2) == 0);
  CHECK(rig.port.servos[7].mem[hls::reg::kLock] == 1);
}

void testReplies() {
  std::printf("reply formats\n");
  Rig rig;
  rig.boot();
  rig.run(20);
  std::vector<std::string> i = split(rig.send("I"));
  CHECK(i.size() == 8 + kNumJoints);
  CHECK(i[0] == "I" && i[1] == "tendra-hand" && i[3] == FIRMWARE_VERSION && i[4] == "hand=v1-hls");
  CHECK(i[5] == "joints=16" && i[6] == "proto=2" && i[7] == "cal=defaults");
  CHECK(i[8] == "index_pip:782.28:2048:1" && i[8 + 15] == "little_mcp_abd:782.28:2048:0");
  std::vector<std::string> f = split(rig.send("F"));
  CHECK(f.size() == 1 + kNumJoints && f[1] == "0.0000,0.0,30,5.0,0,32");  // 32 = not calibrated
  CHECK(f[4] == "nan,0,0,0,0,52");  // offline, not set up (never probed), no zero
  std::vector<std::string> s = split(rig.send("S"));
  CHECK(s.size() == 2 + kNumJoints && s.back() == "0");
  std::vector<std::string> b;
  rig.send("B");
  CHECK(rig.out.last == "B 1 2 3");
  CHECK(startsWith(rig.send("H"), "H online=3 holding=0 link=off"));
  CHECK(startsWith(rig.send("?"), "? P q1..q16"));
}

void testSchedule() {
  std::printf("bus schedule\n");
  Rig rig;
  rig.boot();
  rig.run(20);
  rig.calibrate();
  rig.send(pAll(0.2f).c_str());
  const int before = rig.port.countWrites(scs::kInstSyncWrite);
  rig.run(1000);
  const int frames = rig.port.countWrites(scs::kInstSyncWrite) - before;
  CHECK(frames >= 95 && frames <= 101);  // 100 Hz
  CHECK(rig.hand->health().polls > 500);  // feedback in between
}

void testReviewFindings() {
  std::printf("review 2026-12-15: V mid-move, goal window, raw then joint, uncalibrated seam\n");
  Rig rig;
  rig.boot();
  rig.run(20);
  rig.calibrate();
  // V is refused while the joint moves (a lower acceleration would overshoot the target).
  CHECK(rig.send("V 2 8 60") == "OK");
  CHECK(rig.send("J 2 3.0") == "OK");  // past the 90 deg limit: clamped to it
  rig.run(30);
  CHECK(startsWith(rig.send("V 2 1.5 6"), "ERR index_mcp_flex moving"));
  CHECK(startsWith(rig.send("V 0 1.5 6"), "ERR index_mcp_flex moving"));
  // The streamed goal never leaves the joint window, even at full speed into the limit.
  long lo, hi;
  rig.hand->joint(1).jointTickRange(lo, hi);
  int max_goal = 0;
  for (int k = 0; k < 2000; ++k) {
    rig.run(1);
    max_goal = std::max(max_goal, rig.servo(2).goal());
  }
  CHECK(max_goal <= hi + kServoLimitMarginTicks && rig.servo(2).goal() == hi);
  CHECK(rig.send("V 2 1.5 6") == "OK");  // standing still now
  // Servo-side acceleration backstop follows the ramp's.
  CHECK(rig.servo(2).mem[hls::reg::kAcc] >= kServoAccUnits);
  // A raw move may leave the joint range; joint targets are then refused until it is back.
  rig.send("R");
  rig.run(20);
  CHECK(rig.send("J 1 0.0") == "OK");
  rig.run(500);
  CHECK(rig.send("M 1 -1024") == "OK");  // opening, past 0 deg
  rig.run(2000);
  CHECK(rig.servo(1).goal() == 2048 - 1024);  // raw: only the servo limits apply
  CHECK(startsWith(rig.send("J 1 0.3"), "ERR index_pip after a raw move"));
  CHECK(rig.send("M 1 1000") == "OK");
  rig.run(2000);
  CHECK(rig.send("J 1 0.3") == "OK");  // back inside: joint space again
  // A calibrated joint found far outside its range (zero wrong, or across the seam) is refused.
  rig.send("R");
  rig.servo(3).setPos(4090);
  rig.run(20);
  CHECK(startsWith(rig.send("J 3 0.1"), "ERR index_mcp_abd outside its calibrated range"));
  CHECK(!rig.servo(3).torque());
  // K on a holding joint is refused (the joint window depends on the scale: it would move).
  rig.send("R");
  rig.run(20);
  CHECK(rig.send("J 1 1.0") == "OK");
  rig.run(1500);
  const int held = rig.servo(1).goal();
  CHECK(startsWith(rig.send("K 1 400"), "ERR index_pip is holding"));
  rig.run(50);
  CHECK(rig.servo(1).goal() == held);
  rig.send("R");
  rig.run(20);
  CHECK(rig.send("K 1 400") == "OK");
  // The ramp's acceleration is capped to what the servo's backstop (254 units) can follow.
  CHECK(rig.send("K 1 2000") == "OK" && rig.send("V 1 8 60") == "OK");
  CHECK(rig.hand->joint(0).cal().max_acc <= 254.0f * 100.0f / (1.2f * 2000.0f) + 1e-3f);
  // Unknown commands do not feed the watchdog.
  CHECK(rig.send("W 100 0") == "OK");
  for (int k = 0; k < 30; ++k) {
    rig.send("Q");
    rig.run(10);
  }
  CHECK(rig.hand->link() != LinkState::kOk);
}

}  // namespace

int main() {
  testProtocol();
  testRamp();
  testBus(false);
  testBus(true);
  testBootSafety();
  testTorqueOnWithoutJump();
  testRefusals();
  testOutsideServoLimits();
  testFaults();
  testLostServo();
  testWatchdog();
  testSupplyAndBudget();
  testCalibration();
  testServoSetup();
  testReplies();
  testSchedule();
  testReviewFindings();
  std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
