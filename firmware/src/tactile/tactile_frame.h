// Binary sample frame of the tactile bench (pure C++, no Arduino: unit-tested on the PC).
//
// Layout, little endian (the PC side is software/tendra/tactile.py, keep both in sync):
//
//   0   2   sync       0xA5 0x5A
//   2   1   version    1
//   3   1   n_chips    N (0..kMaxChips)
//   4   4   seq        u32, +1 per frame (gaps = frames dropped)
//   8   4   t_us       u32, micros() at the start of the scan (wraps every 71 min)
//   12  1   cfg0       GAIN_SEL << 4 | RES (0..3)   (both apply to all chips)
//   13  1   cfg1       DIG_FILT << 2 | OSR
//   14  9*N chips      mux_ch u8 (0xFF = no mux), addr u8, status u8, x i16, y i16, z i16
//   ..  2   crc16      CRC-16/CCITT-FALSE over bytes 2 .. end of chips (sync excluded)
//
// status = the MLX90393 status byte with bit 7 replaced by our own "read failed" flag (the chip's
// bit 7 is BURST mode, which is not useful here). Raw x/y/z are ADC counts; the PC converts to
// microtesla with the sensitivity for the gain/res in the header (datasheet table, see mlx90393.cpp).
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace tactile {

constexpr uint8_t kSync0 = 0xA5;
constexpr uint8_t kSync1 = 0x5A;
constexpr uint8_t kVersion = 1;
constexpr uint8_t kMaxChips = 32;
constexpr size_t kHeaderBytes = 14;
constexpr size_t kChipBytes = 9;
constexpr size_t kCrcBytes = 2;
constexpr size_t kMaxFrameBytes = kHeaderBytes + kChipBytes * kMaxChips + kCrcBytes;
constexpr uint8_t kNoMux = 0xFF;
constexpr uint8_t kStatusFail = 0x80;  // our flag: the I2C read failed, x/y/z are 0

struct ChipSample {
  uint8_t mux_ch = kNoMux;
  uint8_t addr = 0;
  uint8_t status = 0;
  int16_t x = 0, y = 0, z = 0;
};

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final xor. ("123456789" -> 0x29B1)
inline uint16_t crc16(const uint8_t* data, size_t n, uint16_t crc = 0xFFFF) {
  for (size_t i = 0; i < n; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int b = 0; b < 8; ++b) crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                                     : static_cast<uint16_t>(crc << 1);
  }
  return crc;
}

inline void put16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
inline void put32(uint8_t* p, uint32_t v) {
  for (int i = 0; i < 4; ++i) p[i] = (v >> (8 * i)) & 0xFF;
}

// Writes one frame into `out` (at least kMaxFrameBytes). Returns its length, 0 if n > kMaxChips.
inline size_t encodeFrame(uint8_t* out, uint32_t seq, uint32_t t_us, uint8_t cfg0, uint8_t cfg1,
                          const ChipSample* chips, size_t n) {
  if (n > kMaxChips) return 0;
  out[0] = kSync0;
  out[1] = kSync1;
  out[2] = kVersion;
  out[3] = static_cast<uint8_t>(n);
  put32(out + 4, seq);
  put32(out + 8, t_us);
  out[12] = cfg0;
  out[13] = cfg1;
  uint8_t* p = out + kHeaderBytes;
  for (size_t i = 0; i < n; ++i, p += kChipBytes) {
    p[0] = chips[i].mux_ch;
    p[1] = chips[i].addr;
    p[2] = chips[i].status;
    put16(p + 3, static_cast<uint16_t>(chips[i].x));
    put16(p + 5, static_cast<uint16_t>(chips[i].y));
    put16(p + 7, static_cast<uint16_t>(chips[i].z));
  }
  size_t body = kHeaderBytes + kChipBytes * n;
  put16(out + body, crc16(out + 2, body - 2));
  return body + kCrcBytes;
}

}  // namespace tactile
