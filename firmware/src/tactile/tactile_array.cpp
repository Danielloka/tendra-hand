#include "tactile_array.h"

// Standard I2C bus-clear: a chip that lost its clock mid-byte keeps SDA low until it has seen 9
// clocks. Only open-drain outputs are used (the pull-ups do the "high"), so nothing is driven hard.
bool TactileArray::freeBus() {
  pinMode(sda_, INPUT_PULLUP);
  pinMode(scl_, OUTPUT_OPEN_DRAIN);
  digitalWrite(scl_, HIGH);
  delayMicroseconds(5);
  for (int i = 0; i < 9 && digitalRead(sda_) == LOW; ++i) {
    digitalWrite(scl_, LOW);
    delayMicroseconds(5);
    digitalWrite(scl_, HIGH);
    delayMicroseconds(5);
  }
  // STOP condition: SDA low -> high while SCL is high.
  pinMode(sda_, OUTPUT_OPEN_DRAIN);
  digitalWrite(sda_, LOW);
  delayMicroseconds(5);
  digitalWrite(scl_, HIGH);
  delayMicroseconds(5);
  digitalWrite(sda_, HIGH);
  delayMicroseconds(5);
  pinMode(sda_, INPUT_PULLUP);
  return digitalRead(sda_) == HIGH;
}

bool TactileArray::recover() {
  ++recoveries;
  lastRecoverMs_ = millis();
  wire_->end();
  bool ok = freeBus();
  wire_->begin(sda_, scl_, tactile::kI2cHz);
  wire_->setTimeOut(5);
  curCh_ = 0xFE;
  if (n_ > 0) setConfig(cfg_);  // chips may have lost state: reset, configure, restart
  return ok;
}

void TactileArray::begin(TwoWire& wire, int sda, int scl) {
  wire_ = &wire;
  sda_ = sda;
  scl_ = scl;
  pinMode(sda, INPUT_PULLUP);
  if (digitalRead(sda) == LOW) freeBus();  // only reached after main's ULN2003 check passed
  wire.begin(sda, scl, tactile::kI2cHz);
  wire.setTimeOut(5);  // ms: a stuck bus must not hang the loop
}

bool TactileArray::selectMux(uint8_t ch) {
  if (!useMux_ || ch == tactile::kNoMux) return true;
  if (ch == curCh_) return true;
  wire_->beginTransmission(tactile::kMuxAddr);
  wire_->write(static_cast<uint8_t>(1u << ch));
  if (wire_->endTransmission() != 0) return false;
  curCh_ = ch;
  return true;
}

size_t TactileArray::add(uint8_t muxCh, uint8_t addr) {
  if (n_ >= tactile::kMaxChips) return n_;
  slots_[n_].muxCh = muxCh;
  slots_[n_].dev.attach(wire_, addr);
  slots_[n_].dev.clearCounters();
  slots_[n_].failed = true;
  ++n_;
  return n_;
}

size_t TactileArray::scan() {
  n_ = 0;
  curCh_ = 0xFE;
  const uint8_t chans = useMux_ ? 8 : 1;
  for (uint8_t c = 0; c < chans; ++c) {
    uint8_t ch = useMux_ ? c : tactile::kNoMux;
    if (!selectMux(ch)) continue;  // no mux answered: skip this channel
    for (uint8_t a = tactile::kScanFirst; a <= tactile::kScanLast; ++a) {
      Mlx90393 probe;
      probe.attach(wire_, a);
      if (probe.present()) add(ch, a);
    }
  }
  setConfig(cfg_);  // reset + configure + start every chip found
  return n_;
}

size_t TactileArray::scanList(const uint8_t* addrs, size_t n) {
  n_ = 0;
  useMux_ = false;
  for (size_t i = 0; i < n; ++i) {
    Mlx90393 probe;
    probe.attach(wire_, addrs[i]);
    if (probe.present()) add(tactile::kNoMux, addrs[i]);
  }
  setConfig(cfg_);
  return n_;
}

bool TactileArray::setConfig(const Mlx90393::Config& cfg) {
  cfg_ = cfg;
  bool ok = true;
  for (size_t i = 0; i < n_; ++i) {
    if (!selectMux(slots_[i].muxCh)) { ok = false; continue; }
    Mlx90393& d = slots_[i].dev;
    ok &= d.reset();
    ok &= d.configure(cfg_);
  }
  return startAll() && ok;
}

bool TactileArray::startAll() {
  bool ok = true;
  for (size_t i = 0; i < n_; ++i) {
    if (!selectMux(slots_[i].muxCh)) { ok = false; continue; }
    Mlx90393& d = slots_[i].dev;
    if (mode_ == Mode::Burst) ok &= d.startBurst();
    else d.exitMode();  // single mode: chips idle until sample() triggers them
  }
  return ok;
}

bool TactileArray::setMode(Mode m) {
  for (size_t i = 0; i < n_; ++i) {  // leave the old mode first
    if (selectMux(slots_[i].muxCh)) slots_[i].dev.exitMode();
  }
  mode_ = m;
  return startAll();
}

uint32_t TactileArray::sample() {
  const uint32_t t0 = micros();
  if (mode_ == Mode::Single) {
    for (size_t i = 0; i < n_; ++i) {  // start all conversions
      if (selectMux(slots_[i].muxCh)) slots_[i].dev.startSingle();
    }
    const uint32_t wait = Mlx90393::conversionUs(cfg_.osr, cfg_.filt);
    while (micros() - t0 < wait + 150 * n_) yield();  // the chips convert in parallel
  }
  bool allFailed = true;
  for (size_t i = 0; i < n_; ++i) {
    Slot& s = slots_[i];
    s.failed = !selectMux(s.muxCh) || !s.dev.readMeasurement(s.raw);
    if (s.failed) s.raw = Mlx90393::Raw();
    allFailed &= s.failed;
  }
  // Every chip failed: probably a stuck bus. Try once per second to free it.
  if (n_ > 0 && allFailed && millis() - lastRecoverMs_ > 1000) recover();
  return t0;
}

size_t TactileArray::toChipSamples(tactile::ChipSample* out) const {
  for (size_t i = 0; i < n_; ++i) {
    const Slot& s = slots_[i];
    out[i].mux_ch = s.muxCh;
    out[i].addr = s.dev.address();
    out[i].status = (s.raw.status & 0x7F) | (s.failed ? tactile::kStatusFail : 0);
    out[i].x = s.raw.x;
    out[i].y = s.raw.y;
    out[i].z = s.raw.z;
  }
  return n_;
}
