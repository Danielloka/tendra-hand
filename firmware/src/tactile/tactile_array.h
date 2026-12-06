// TactileArray: a set of MLX90393 chips on one I2C bus (optionally behind a TCA9548A mux).
//
// A scan is: trigger every chip, wait ONCE for the conversion, read every chip. The chips convert
// in parallel, so N chips cost one conversion time plus N short reads instead of N conversions.
// Two modes:
//   Burst  : the chips convert continuously by themselves (SB); a scan is just N reads (~0.3 ms
//            each at 400 kHz). Fastest, limited by the chip rate (493 Hz at DIG_FILT 2).
//   Single : a scan = SM to all, wait conversionUs(), read all. Every sample is guaranteed fresh.
#pragma once

#include "mlx90393.h"
#include "tactile_config.h"
#include "tactile_frame.h"

class TactileArray {
 public:
  enum class Mode : uint8_t { Burst, Single };

  struct Slot {
    uint8_t muxCh = tactile::kNoMux;
    Mlx90393 dev;
    bool failed = false;  // last read failed
    Mlx90393::Raw raw;
  };

  // Starts I2C on the given pins (400 kHz). Does not talk to any chip yet. If a chip holds SDA
  // low (stuck after a reset mid-transfer) the bus is freed first (recoverBus()).
  void begin(TwoWire& wire, int sda, int scl);

  // Free a stuck bus: 9 SCL pulses (open drain, 5 us half period) then a STOP, then restart I2C
  // and re-initialise every known chip. Returns true if SDA is high afterwards.
  bool recover();
  uint32_t recoveries = 0;

  void useMux(bool on) { useMux_ = on; }
  bool usesMux() const { return useMux_; }

  // Probe every address 0x0C..0x1B (on every mux channel if the mux is on), reset + configure
  // the chips found and start the current mode. Returns the number of chips.
  size_t scan();
  // Same, but only these 7-bit addresses (no mux): `set addrs 0c,0d`.
  size_t scanList(const uint8_t* addrs, size_t n);

  bool setConfig(const Mlx90393::Config& cfg);  // applies to all chips, restarts the mode
  bool setMode(Mode m);
  const Mlx90393::Config& config() const { return cfg_; }
  Mode mode() const { return mode_; }

  // One scan of all chips. Fills slot(i).raw/failed. Returns the time the scan started (us).
  uint32_t sample();

  size_t size() const { return n_; }
  Slot& slot(size_t i) { return slots_[i]; }
  const Slot& slot(size_t i) const { return slots_[i]; }
  // Convert to the wire format (status bit 7 = read failed).
  size_t toChipSamples(tactile::ChipSample* out) const;

 private:
  bool freeBus();               // the 9-clock routine, no restart
  bool selectMux(uint8_t ch);   // false on failure; ch == kNoMux deselects nothing
  bool startAll();
  size_t add(uint8_t muxCh, uint8_t addr);

  TwoWire* wire_ = nullptr;
  int sda_ = -1, scl_ = -1;
  uint32_t lastRecoverMs_ = 0;
  bool useMux_ = false;
  uint8_t curCh_ = 0xFE;  // unknown
  Mlx90393::Config cfg_;
  Mode mode_ = Mode::Burst;
  Slot slots_[tactile::kMaxChips];
  size_t n_ = 0;
};
