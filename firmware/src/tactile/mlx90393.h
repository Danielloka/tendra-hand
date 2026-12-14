// Mlx90393: minimal I2C driver for the Melexis MLX90393 3-axis magnetometer (Hall, XYZ).
//
// Why our own driver instead of the Adafruit library: the library reads one chip at a time with
// a blocking wait for the conversion, which makes a 5-chip scan ~5x slower. Here "trigger" and
// "read" are separate calls, so TactileArray can start all chips, wait once and read them all
// (parallel conversion). We also need the raw counts, the status byte and error counters, and
// it is ~250 lines with no dependency beyond Wire.
//
// Protocol (datasheet rev 012, section 15): every command is 1+ bytes written, then the chip
// answers with a status byte followed by data. Commands used: SB (start burst), SM (single
// measurement), RM (read measurement), RR/WR (read/write register), EX (exit mode), RT (reset).
// It never touches any pin except through Wire (I2C), so it cannot move a motor.
#pragma once

#include <Arduino.h>
#include <Wire.h>

class Mlx90393 {
 public:
  // Status byte bits (every reply starts with it).
  static constexpr uint8_t kBurst = 0x80, kWoc = 0x40, kSm = 0x20, kError = 0x10, kSed = 0x08,
                           kReset = 0x04;

  struct Config {
    uint8_t gain = 0;  // GAIN_SEL 0..7. 0 = lowest gain, widest range (+-24.6 mT XY at RES 0)
    uint8_t res = 0;   // RES_XYZ 0..3 (0 = 16-bit, signed)
    uint8_t osr = 0;   // oversampling 0..3
    uint8_t filt = 2;  // DIG_FILT 0..7 (more = less noise, slower; 2 = 493 Hz max per chip)
  };

  struct Raw {
    int16_t x = 0, y = 0, z = 0;
    uint8_t status = 0;
  };

  Mlx90393() = default;
  void attach(TwoWire* wire, uint8_t addr) { wire_ = wire; addr_ = addr; }
  uint8_t address() const { return addr_; }

  bool present();                          // does the chip ACK its address? (NOP command)
  bool reset();                            // EX + RT: back to the power-on state
  bool configure(const Config& cfg);       // write GAIN_SEL/RES/OSR/DIG_FILT, verify by read-back
  bool exitMode();                         // EX: leave burst mode (needed before register writes)
  bool startBurst();                       // SB XYZ: the chip converts continuously by itself
  bool startSingle();                      // SM XYZ: one conversion, then read after conversionUs()
  bool readMeasurement(Raw& out);          // RM XYZ. False = I2C failure or chip ERROR bit.

  // Counters since boot (reset by clearCounters()), for the `stats` command.
  uint32_t nackErrors = 0;    // chip did not ACK / bus error
  uint32_t shortReads = 0;    // fewer bytes than expected
  uint32_t chipErrors = 0;    // status ERROR bit set on a command (a real error)
  uint32_t notReady = 0;      // RM answered with ERROR = data not ready (burst polled faster than the chip)
  void clearCounters() { nackErrors = shortReads = chipErrors = notReady = 0; }

  // Datasheet tables (HALLCONF = 0xC, 25 C), uT per LSB. Z is ~1.6x coarser than XY.
  static float sensitivityXY(uint8_t gain, uint8_t res);
  static float sensitivityZ(uint8_t gain, uint8_t res);
  // Time one XYZ conversion needs (+5 % margin), microseconds (datasheet table 19, OSR2 = 0).
  static uint32_t conversionUs(uint8_t osr, uint8_t filt);
  // Datasheet 16.2.5: with HALLCONF 0xC (default) these OSR/DIG_FILT pairs are NOT permitted:
  // (OSR 0, filt 0), (OSR 1, filt 0), (OSR 0, filt 1). configure() refuses them.
  static bool validCombo(uint8_t osr, uint8_t filt);

 private:
  bool transfer(const uint8_t* cmd, uint8_t nCmd, uint8_t* rx, uint8_t nRx, bool errorIsFail = true);
  bool writeRegister(uint8_t reg, uint16_t value);
  bool readRegister(uint8_t reg, uint16_t& value);

  TwoWire* wire_ = nullptr;
  uint8_t addr_ = 0;
};
