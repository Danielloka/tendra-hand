// Bending test for the finger wires (hardware/cad/wire_tray/): up to 3 rigs, one micro servo and one wire chain each.
// Bench only: ESP32-S3 with NOTHING else connected (the pins clash with the V0 motor boards).
//
// Nothing moves at boot: the servo pins stay LOW (no pulses) until "G". "X" stops at once.
// X works at once, without Enter; the rest of that line is ignored.
//   servo signal GPIO 4, 5, 6 (servo power from its own 5 V supply, grounds joined)
//   wire chain   GPIO 15, 16, 7: 3V3 - 1 kOhm - pin - all 4 wires in series - GND.  A broken wire lets the pin go HIGH
// Commands:  G [cycles]  start (default 100000)    X  stop    P us0 us1  servo pulses at -5 and 95 deg (default 1000 2000)
//            M us  hold one position to line up a rig (lets go after 60 s)    R  status    Z  clear the counts
#include <Arduino.h>

constexpr int kRigs = 3, kServo[kRigs] = {4, 5, 6}, kChain[kRigs] = {15, 16, 7};
constexpr uint32_t kPeriodMs = 1000, kOpenUs = 10, kReportEvery = 100;
constexpr uint32_t kHoldMs = 60000, kRampMs = 1000;
constexpr long kDefaultCycles = 100000, kMaxCycles = 5000000;
constexpr int kMinUs = 700, kMaxUs = 2300;

struct Chain {
  volatile uint32_t rose = 0, roseCycle = 0, opens = 0, longest = 0, firstOpen = 0;
  volatile bool high = false, counted = false;
};
static Chain chain[kRigs];
static volatile uint32_t cycles = 0;
static uint32_t target = 0, t0 = 0, holdStart = 0;
static int us0 = 1000, us1 = 2000, hold = 0;
static int pos = 0, rampFrom = 0;  // last pulse sent (0 = none since boot), and where the soft start begins
static bool running = false;

// Called on every edge, and from loop() with interrupts off: a wire that breaks for good never gives a closing edge,
// so the open is counted as soon as it has lasted kOpenUs, with the cycle in which it began.
static void IRAM_ATTR update(int i) {
  Chain& c = chain[i];
  const uint32_t now = micros();
  const bool isHigh = digitalRead(kChain[i]);
  if (isHigh && !c.high) c.high = true, c.counted = false, c.rose = now, c.roseCycle = cycles;
  if (!c.high) return;
  const uint32_t d = now - c.rose;
  if (d >= kOpenUs) {
    if (!c.counted) {
      if (!c.opens) c.firstOpen = c.roseCycle;
      c.opens = c.opens + 1, c.counted = true;
    }
    if (d > c.longest) c.longest = d;
  }
  if (!isHigh) c.high = false;
}

static void IRAM_ATTR edge(void* arg) { update(reinterpret_cast<intptr_t>(arg)); }

static void pulse(int us) {  // 0 = no pulses: the servo goes limp
  if (us) pos = us;
  for (int i = 0; i < kRigs; i++) ledcWrite(i, us ? static_cast<uint32_t>(us) * 16384u / 20000u : 0);
}

static void stop() {
  running = false, hold = 0;
  pulse(0);
}

static void report() {
  Serial.printf("cycles=%lu %s", static_cast<unsigned long>(cycles), running ? "running" : "stopped");
  for (int i = 0; i < kRigs; i++) {
    const Chain& c = chain[i];
    Serial.printf(" | rig%d %s opens=%lu longest_us=%lu first_at=%lu", i + 1, digitalRead(kChain[i]) ? "OPEN NOW" : "ok",
                  static_cast<unsigned long>(c.opens), static_cast<unsigned long>(c.longest),
                  static_cast<unsigned long>(c.firstOpen));
  }
  Serial.println();
}

// Reads up to two whole numbers. Returns how many, or -1 if there is anything else in the text.
static int numbers(const char* s, long* out) {
  if (*s && *s != ' ') return -1;
  for (int n = 0;; n++) {
    while (*s == ' ') s++;
    if (!*s) return n;
    if (n == 2) return -1;
    char* end;
    out[n] = strtol(s, &end, 10);
    if (end == s || (*end && *end != ' ')) return -1;
    s = end;
  }
}

static void command(char* s) {
  const char k = toupper(s[0]);
  long v[2] = {0, 0};
  const int n = numbers(s + 1, v);
  const long a = v[0], b = v[1];
  auto ok = [](long us) { return us >= kMinUs && us <= kMaxUs; };
  if (k == 'G' && (n == 0 || (n == 1 && a >= 1 && a <= kMaxCycles))) {
    target = cycles + (n ? a : kDefaultCycles);
    rampFrom = pos ? pos : us0;  // soft start from the last known position; the first pulse after power-on can still jump
    hold = 0, t0 = millis() + kRampMs, running = true;
    Serial.printf("running to %lu cycles\n", static_cast<unsigned long>(target));
  } else if (k == 'P' && n == 2 && ok(a) && ok(b)) {
    stop(), us0 = a, us1 = b, Serial.printf("pulses %d..%d us\n", us0, us1);
  } else if (k == 'M' && n == 1 && ok(a)) {
    stop(), hold = a, holdStart = millis(), pulse(hold);
    Serial.printf("holding %d us for 60 s (X = let go)\n", hold);
  } else if (k == 'R' && n == 0) {
    report();
  } else if (k == 'Z' && n == 0 && !running) {
    noInterrupts();
    cycles = 0;
    for (auto& c : chain) c.opens = 0, c.longest = 0, c.firstOpen = 0, c.high = false;  // still open = counted again
    interrupts();
    Serial.println("cleared");
  } else {
    Serial.println("? G [cycles 1..5000000] | X | P us0 us1 | M us | R | Z (when stopped); pulses 700..2300 us");
  }
}

void setup() {
  for (int p : kServo) pinMode(p, OUTPUT), digitalWrite(p, LOW);
  for (int i = 0; i < kRigs; i++) {
    ledcSetup(i, 50, 14);
    ledcWrite(i, 0);
    ledcAttachPin(kServo[i], i);
    pinMode(kChain[i], INPUT);
    attachInterruptArg(kChain[i], edge, reinterpret_cast<void*>(static_cast<intptr_t>(i)), CHANGE);
  }
  Serial.begin(921600);
  Serial.println("wire_test: stopped. G = go, X = stop");
}

void loop() {
  static char line[32];
  static size_t n = 0;
  static bool skip = false;  // ignore the rest of this line: it held an X, or it is too long
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == 'X' || c == 'x') {  // stops on the byte itself, also in the middle of a half-typed line. No other command has an X
      stop(), Serial.println("stopped");
      n = 0, skip = true;
    } else if (c == '\n' || c == '\r') {
      line[n] = 0;
      if (n && !skip) command(line);
      n = 0, skip = false;
    } else if (!skip) {
      if (n < sizeof line - 1) {
        line[n++] = c;
      } else {
        n = 0, skip = true, Serial.println("? line too long, ignored");
      }
    }
  }
  for (int i = 0; i < kRigs; i++) {
    noInterrupts();
    update(i);
    interrupts();
  }
  if (hold && millis() - holdStart >= kHoldMs) stop(), Serial.println("let go after 60 s");
  if (!running) return;
  const int32_t t = static_cast<int32_t>(millis() - t0);  // negative during the soft start
  if (t >= static_cast<int32_t>(kPeriodMs)) {
    t0 += kPeriodMs, cycles = cycles + 1;
    if (cycles % kReportEvery == 0) report();
    if (cycles >= target) {
      stop(), Serial.println("done"), report();
      return;
    }
  }
  static uint32_t last = 0;
  if (millis() - last >= 20) {  // a smooth sine, one step per servo pulse
    last = millis();
    if (t < 0) {
      pulse(us0 + (rampFrom - us0) * -t / static_cast<int32_t>(kRampMs));
      return;
    }
    const float x = 0.5f - 0.5f * cosf(2 * PI * (millis() - t0) / kPeriodMs);
    pulse(us0 + static_cast<int>(x * (us1 - us0)));
  }
}
