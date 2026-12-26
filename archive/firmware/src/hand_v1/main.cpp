// Tendra Hand V1 firmware (env hand_v1_servo): 16 Feetech HLS3606M servos on one TTL bus.
//
// This file is only the Arduino glue: USB serial in/out, the servo UART, and the flash backend
// for the calibration. Everything else is plain C++ (hand.cpp, hls_servo.cpp, commands.cpp) and
// is unit-tested on the PC (test/host/test_hls.cpp). Protocol: commands.h / firmware/README.md.
//
// Safety at boot: the servo UART is the only peripheral touched; every servo gets torque OFF
// (broadcast x3, then one by one), the calibration is loaded, and nothing moves until the PC
// sends P, J, M or C i center. This board drives no motor pins directly.
#include <Arduino.h>
#include <Preferences.h>

#include "cal_store.h"
#include "commands.h"
#include "config_v1.h"
#include "hand.h"
#include "scs_bus.h"
#include "scs_uart_port.h"

namespace {

class NvsStorage : public CalStorage {
 public:
  bool load(StoredCal& out) override {
    Preferences p;
    if (!p.begin(kNamespace, true)) return false;
    const size_t n = p.getBytesLength(kKey) == sizeof(StoredCal) ? p.getBytes(kKey, &out, sizeof(out)) : 0;
    p.end();
    return n == sizeof(StoredCal) && calValid(out);
  }
  bool save(const StoredCal& in) override {
    Preferences p;
    if (!p.begin(kNamespace, false)) return false;
    const size_t n = p.putBytes(kKey, &in, sizeof(in));
    p.end();
    StoredCal check;  // read back: a save only counts if it really is in flash
    return n == sizeof(in) && load(check) && memcmp(&check, &in, sizeof(in)) == 0;
  }
  bool erase() override {
    Preferences p;
    if (!p.begin(kNamespace, false)) return false;
    const bool ok = p.remove(kKey);
    p.end();
    return ok;
  }

 private:
  static constexpr const char* kNamespace = "tendra";
  static constexpr const char* kKey = "cal_v1hls";
};

class SerialOut : public Out {
 public:
  void write(const char* s) override { Serial.print(s); }
};

ScsUartPort g_port(Serial1);
ScsBus g_bus(g_port, kServoReplyTimeoutUs);
HlsHand g_hand(g_bus);
NvsStorage g_store;
SerialOut g_out;
CommandHandler g_cmd(g_hand, g_store, g_out);

constexpr size_t kLineMax = 400;  // "P" with 16 values needs ~160 characters
char g_line[kLineMax];
size_t g_len = 0;
bool g_overflow = false;

void readSerial() {
  // A bounded number of bytes per loop, so a flood of input cannot starve the bus schedule.
  for (int budget = 256; budget > 0 && Serial.available() > 0; --budget) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (g_overflow) {
        g_out.printf("ERR line too long\n");
      } else if (g_len > 0) {
        g_line[g_len] = '\0';
        g_cmd.handleLine(g_line, millis());
      }
      g_len = 0;
      g_overflow = false;
    } else if (g_len < kLineMax - 1) {
      g_line[g_len++] = c;
    } else {
      g_overflow = true;  // drop the rest of this line, answer once at its end
    }
  }
}

}  // namespace

void setup() {
  // Servo bus first, then torque off everywhere. No other pin is driven.
  g_port.begin(kServoBaud, kServoUartRxPin, kServoUartTxPin);
  delay(50);  // servos that powered up with the board need a moment before they listen
  g_hand.begin(micros(), millis());
  StoredCal cal;
  if (g_store.load(cal) && g_hand.importCal(cal)) g_hand.setCalFromFlash(true);
  Serial.begin(921600);  // native USB CDC ignores the baud rate
  // Never block loop() on a host that stopped reading: drop the reply instead (the servos keep
  // their goals either way, but the goal stream and the supervisor must keep running).
  Serial.setTxTimeoutMs(0);
}

void loop() {
  readSerial();
  g_hand.step(micros(), millis());
}
