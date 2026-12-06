// Tactile bench firmware (env `tactile_bench`): reads 1..32 MLX90393 chips and streams them to
// the PC over USB CDC. It never moves anything: at boot it parks every V0 motor pin LOW (GPIO
// 17/18 as pulled-down inputs), refuses to start I2C if SDA/SCL look pulled down by a ULN2003,
// and after that it only talks I2C.
// Nothing streams until the PC sends `start`. Protocol: firmware/README.md ("Tactile bench").
#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"  // V0 pin map: only to park every V0 motor pin LOW at boot
#include "tactile_array.h"
#include "tactile_config.h"
#include "tactile_frame.h"

namespace {

constexpr int kMinBusMv = 2900;  // an idle I2C line with pull-ups to 3V3 reads ~3.1-3.3 V

// Average of 8 analog readings in mV, or -1 if the pin has no ADC (ESP32-S3: GPIO 1-10 = ADC1).
int pinMilliVolts(int pin) {
  if (pin < 1 || pin > 10) return -1;
  long sum = 0;
  for (int i = 0; i < 8; ++i) sum += analogReadMilliVolts(pin);
  return static_cast<int>(sum / 8);
}

TactileArray array;
bool streaming = false;
bool binaryMode = true;
bool i2cReady = false;      // false if the boot check found SDA/SCL pulled low
uint32_t txDrops = 0;       // frames skipped because the USB buffer was full
float targetHz = 100;  // 0 = as fast as the bus allows
uint32_t seq = 0;
uint32_t nextDue = 0;

// Rate statistics over a 1 s window.
uint32_t winStart = 0, winCount = 0, overruns = 0, maxScanUs = 0;
float achievedHz = 0;
uint32_t totalFrames = 0;

char line[96];
size_t lineLen = 0;
bool lineTooLong = false;

uint8_t cfg0() { return (array.config().gain << 4) | (array.config().res & 3); }
uint8_t cfg1() { return (array.config().filt << 2) | (array.config().osr & 3); }

void printInfo() {
  const auto& c = array.config();
  Serial.printf("OK %s i2c=%u Hz sda=%d scl=%d chips=%u mux=%d mode=%s gain=%u res=%u osr=%u filt=%u "
                "rate=%.0f fmt=%s i2c_ready=%d wire1=reserved(not used)\n",
                tactile::kFirmwareVersion, (unsigned)tactile::kI2cHz, TACTILE_SDA, TACTILE_SCL,
                (unsigned)array.size(), array.usesMux(),
                array.mode() == TactileArray::Mode::Burst ? "burst" : "single", c.gain, c.res, c.osr,
                c.filt, targetHz, binaryMode ? "bin" : "text", i2cReady);
}

void printScan() {
  Serial.printf("OK found %u\n", (unsigned)array.size());
  for (size_t i = 0; i < array.size(); ++i) {
    const auto& s = array.slot(i);
    if (s.muxCh == tactile::kNoMux) Serial.printf("# chip %u addr=0x%02X\n", (unsigned)i, s.dev.address());
    else Serial.printf("# chip %u mux=%u addr=0x%02X\n", (unsigned)i, s.muxCh, s.dev.address());
  }
}

void printStats() {
  Serial.printf("OK frames=%lu hz=%.1f overruns=%lu max_scan_us=%lu tx_drops=%lu bus_recoveries=%lu\n",
                (unsigned long)totalFrames, achievedHz, (unsigned long)overruns,
                (unsigned long)maxScanUs, (unsigned long)txDrops, (unsigned long)array.recoveries);
  for (size_t i = 0; i < array.size(); ++i) {
    const auto& d = array.slot(i).dev;
    Serial.printf("# chip %u addr=0x%02X nack=%lu short=%lu chip_err=%lu not_ready=%lu\n", (unsigned)i,
                  d.address(), (unsigned long)d.nackErrors, (unsigned long)d.shortReads,
                  (unsigned long)d.chipErrors, (unsigned long)d.notReady);
  }
  overruns = 0;
  maxScanUs = 0;
}

// One scan -> one frame (binary) or one line (text, microtesla).
void emitSample() {
  uint32_t t = array.sample();
  uint32_t dt = micros() - t;
  if (dt > maxScanUs) maxScanUs = dt;
  tactile::ChipSample cs[tactile::kMaxChips];
  size_t n = array.toChipSamples(cs);
  if (binaryMode) {
    uint8_t buf[tactile::kMaxFrameBytes];
    size_t len = tactile::encodeFrame(buf, seq, t, cfg0(), cfg1(), cs, n);
    // Never block on a PC that is not reading: skip the frame (the seq gap shows it) and count it.
    if (static_cast<size_t>(Serial.availableForWrite()) >= len) Serial.write(buf, len);
    else ++txDrops;
  } else {
    const auto& c = array.config();
    float sxy = Mlx90393::sensitivityXY(c.gain, c.res), sz = Mlx90393::sensitivityZ(c.gain, c.res);
    Serial.printf("S %lu %lu", (unsigned long)seq, (unsigned long)t);
    for (size_t i = 0; i < n; ++i) {
      if (cs[i].status & tactile::kStatusFail) Serial.printf(" | %02X FAIL", cs[i].addr);
      else Serial.printf(" | %02X %.1f %.1f %.1f", cs[i].addr, cs[i].x * sxy, cs[i].y * sxy, cs[i].z * sz);
    }
    Serial.println();
  }
  ++seq;
  ++totalFrames;
  ++winCount;
}

bool parseInt(const char* s, long lo, long hi, long& out) {
  char* end;
  long v = strtol(s, &end, 10);
  if (end == s || *end != '\0' || v < lo || v > hi) return false;
  out = v;
  return true;
}

void applyConfig(Mlx90393::Config c) {
  bool was = streaming;
  streaming = false;
  Serial.println(array.setConfig(c) ? "OK" : "ERR config failed on some chip (see `stats`)");
  streaming = was;
}

void handle(char* cmd) {
  char* tok[8];
  size_t nt = 0;
  for (char* p = strtok(cmd, " \t"); p && nt < 8; p = strtok(nullptr, " \t")) tok[nt++] = p;
  if (nt == 0) return;
  const char* c = tok[0];
  long v;
  const bool needsI2c = !strcmp(c, "scan") || !strcmp(c, "start") || !strcmp(c, "addrs") ||
                        !strcmp(c, "set") || !strcmp(c, "recover") || !strcmp(c, "mode") ||
                        !strcmp(c, "mux");
  if (needsI2c && !i2cReady) {
    Serial.println("ERR I2C not started (SDA/SCL were pulled low at boot; fix wiring, reset the board)");
    return;
  }
  if (!strcmp(c, "info")) printInfo();
  else if (!strcmp(c, "scan")) {
    streaming = false;
    array.scan();
    printScan();
  } else if (!strcmp(c, "start")) {
    if (nt > 1) {
      char* end;
      float hz = strtof(tok[1], &end);
      // 0 = as fast as possible, otherwise 1..2000 Hz; rejects NaN, inf, garbage, "5x"
      bool ok = end != tok[1] && *end == '\0' && isfinite(hz) && (hz == 0 || (hz >= 1 && hz <= 2000));
      if (!ok) { Serial.println("ERR start <hz: 0 or 1..2000>"); return; }
      targetHz = hz;
    }
    if (array.size() == 0) { Serial.println("ERR no chips (run `scan`)"); return; }
    seq = 0;
    winStart = micros(); winCount = 0; overruns = 0; maxScanUs = 0;
    nextDue = micros();
    streaming = true;
    Serial.printf("OK start %.0f Hz %s\n", targetHz, binaryMode ? "bin" : "text");
  } else if (!strcmp(c, "stop")) {
    streaming = false;
    Serial.println("OK");
  } else if (!strcmp(c, "stats")) printStats();
  else if (!strcmp(c, "recover")) {
    streaming = false;
    Serial.println(array.recover() ? "OK bus free" : "ERR SDA still low");
  }
  else if (!strcmp(c, "mode") && nt > 1) {  // mode text|bin|burst|single
    if (!strcmp(tok[1], "text")) binaryMode = false;
    else if (!strcmp(tok[1], "bin")) binaryMode = true;
    else if (!strcmp(tok[1], "burst") || !strcmp(tok[1], "single")) {
      array.setMode(tok[1][0] == 'b' ? TactileArray::Mode::Burst : TactileArray::Mode::Single);
    } else { Serial.println("ERR mode text|bin|burst|single"); return; }
    Serial.println("OK");
  } else if (!strcmp(c, "mux") && nt > 1) {
    array.useMux(!strcmp(tok[1], "on"));
    Serial.println("OK (run `scan`)");
  } else if (!strcmp(c, "addrs") && nt > 1) {  // addrs 0c 0d 0e   (hex, no mux)
    uint8_t a[tactile::kMaxChips];
    size_t n = 0;
    for (size_t i = 1; i < nt; ++i) {
      char* end;
      long v16 = strtol(tok[i], &end, 16);
      if (end == tok[i] || *end != '\0' || v16 < 0x08 || v16 > 0x77 || n >= tactile::kMaxChips) {
        Serial.println("ERR addrs: hex 7-bit addresses 08..77 (max 32)");
        return;
      }
      a[n++] = static_cast<uint8_t>(v16);
    }
    streaming = false;
    array.scanList(a, n);
    printScan();
  } else if (!strcmp(c, "set") && nt > 2) {
    Mlx90393::Config cfg = array.config();
    const char* k = tok[1];
    if (!strcmp(k, "gain") && parseInt(tok[2], 0, 7, v)) cfg.gain = v;
    // RES 2/3 use offset-binary data, which this driver does not decode: limit to 0/1.
    else if (!strcmp(k, "res") && parseInt(tok[2], 0, 1, v)) cfg.res = v;
    else if (!strcmp(k, "osr") && parseInt(tok[2], 0, 3, v)) cfg.osr = v;
    else if (!strcmp(k, "filt") && parseInt(tok[2], 0, 7, v)) cfg.filt = v;
    else { Serial.println("ERR set gain 0-7 | res 0-1 | osr 0-3 | filt 0-7"); return; }
    if (!Mlx90393::validCombo(cfg.osr, cfg.filt)) {
      Serial.println("ERR osr/filt pair not permitted (datasheet: not osr0+filt0, osr1+filt0, osr0+filt1)");
      return;
    }
    applyConfig(cfg);
  } else Serial.println("ERR commands: info scan start <hz> stop stats recover mode text|bin|burst|single "
                        "mux on|off addrs <hex..> set gain|res|osr|filt <n>");
}

void pollSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (lineTooLong) Serial.println("ERR line too long");
      else {
        line[lineLen] = 0;
        handle(line);
      }
      lineLen = 0;
      lineTooLong = false;
    } else if (lineLen < sizeof(line) - 1) line[lineLen++] = ch;
    else lineTooLong = true;
  }
}

}  // namespace

void setup() {
  // 1. Safety first, like src/main.cpp: if this board is wired as the V0 hand, every ULN2003 input
  //    pin is driven LOW (coils off) before anything else. This also parks GPIO 43 (UART0 TX idles
  //    HIGH = motor 8 coil on). The two I2C pins are skipped: they are checked below instead.
  //    Optional variant for a V0 board: -DTACTILE_SDA=3 -DTACTILE_SCL=44 (the only pins V0 leaves free).
  for (const JointConfig& j : kJoints) {
    for (uint8_t pin : j.pins) {
      if (pin == TACTILE_SDA || pin == TACTILE_SCL) continue;
      if (pin == 17 || pin == 18) {
        // GPIO 17/18 are the servo UART on a V1 board (18 = RX, driven HIGH by the FE-URT-1):
        // never drive them. A pull-down keeps a V0 ULN2003 input off, and a V1 adapter wins.
        pinMode(pin, INPUT_PULLDOWN);
        continue;
      }
      pinMode(pin, OUTPUT);
      digitalWrite(pin, LOW);
    }
  }
  Serial.begin(tactile::kBaud);
  Serial.setTxTimeoutMs(0);  // never block when the PC is not reading: drop instead
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);

  // 2. ULN2003 / stuck-bus check: with the weak internal pull-ups a free I2C line reads HIGH. A
  //    ULN2003 input (a Darlington base) or a short holds it LOW: then do NOT start I2C and drive
  //    both pins LOW so a board wired as V0 stays de-energised. The board stays in a safe idle loop
  //    that still answers `info`.
  //    With the fingertip's 2.2 k pull-ups on the bus a ULN2003 input still sits at ~2.4 V, which
  //    digitalRead may call HIGH, so on ADC pins the voltage is measured: below 2.9 V = refuse.
  pinMode(TACTILE_SDA, INPUT_PULLUP);
  pinMode(TACTILE_SCL, INPUT_PULLUP);
  delay(1);
  const int mvSda = pinMilliVolts(TACTILE_SDA), mvScl = pinMilliVolts(TACTILE_SCL);
  pinMode(TACTILE_SDA, INPUT_PULLUP);  // analogRead changed the pin mode: restore for Wire
  pinMode(TACTILE_SCL, INPUT_PULLUP);
  delay(1);
  const bool lowMv = (mvSda >= 0 && mvSda < kMinBusMv) || (mvScl >= 0 && mvScl < kMinBusMv);
  if (lowMv || digitalRead(TACTILE_SDA) == LOW || digitalRead(TACTILE_SCL) == LOW) {
    pinMode(TACTILE_SDA, OUTPUT);
    pinMode(TACTILE_SCL, OUTPUT);
    digitalWrite(TACTILE_SDA, LOW);
    digitalWrite(TACTILE_SCL, LOW);
    i2cReady = false;
    Serial.printf("ERR SDA/SCL pulled low (SDA %d mV, SCL %d mV; -1 = not measurable): ULN2003 board "
                  "or stuck bus, I2C not started\n", mvSda, mvScl);
    return;
  }
  i2cReady = true;
  array.begin(Wire, TACTILE_SDA, TACTILE_SCL);  // Wire1 (GPIO 10/11) is reserved, not started
  array.scan();  // auto-detect at boot; streaming stays off until `start`
  Serial.printf("# %s ready. ", tactile::kFirmwareVersion);
  printScan();
}

void loop() {
  pollSerial();
  if (!streaming || !i2cReady) return;
  uint32_t now = micros();
  if (targetHz > 0) {
    if ((int32_t)(now - nextDue) < 0) return;
    uint32_t period = static_cast<uint32_t>(1e6f / targetHz);
    nextDue += period;
    if ((int32_t)(micros() - nextDue) > 0) {  // behind schedule: count it, don't burst to catch up
      ++overruns;
      nextDue = micros();
    }
  }
  emitSample();
  uint32_t w = micros() - winStart;
  if (w >= 1000000) {
    achievedHz = winCount * 1e6f / w;
    winStart = micros();
    winCount = 0;
    if (!binaryMode) Serial.printf("# %.1f Hz\n", achievedHz);
  }
}
