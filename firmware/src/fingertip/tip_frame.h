// Fingertip v3 data frame (tip -> PC). Plain C++, no hardware: also compiled in the PC tests.
// Keep in sync with software/tendra/fingertip.py.
//
//   A5 5B | version | flags | seq u16 | t_us u32 | 88 x u16 touch (row by row) | 4 x Hall (x y z i16, temp u8, status u8)
//   (temp = top 8 of the 10 bits, the 2 low ones are bits 7:6 of status)
//   | n_imu u8 | n_imu x (ax ay az i16) | CRC-16/CCITT over everything before it.   Little endian.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace tip {
constexpr uint8_t kVersion = 2, kRows = 11, kCols = 8, kHalls = 4, kMaxImu = 16;
constexpr size_t kFixed = 10 + 2 * kRows * kCols + 8 * kHalls + 1;
constexpr size_t kMaxFrame = kFixed + 6 * kMaxImu + 2;

struct Hall {
  int16_t x, y, z;  // raw 12-bit counts
  uint16_t temp;    // 10 bits, 0.96 K each: a kelvin looks like 0.1 N, so 8 bits (3.84 K) are too coarse
  uint8_t status;   // 0 ok, 1 no answer, 2 damaged or chip lost its setting, 3 not a new sample, 4 field too strong
};

struct Frame {
  uint8_t flags = 0;  // bit 0: IMU missing, bit 1: IMU samples lost, bit 2: touch grid not read
  uint16_t seq = 0;
  uint32_t t_us = 0;
  uint16_t touch[kRows][kCols] = {};  // 0..16380 = column voltage / supply (4 x 12 bit summed)
  Hall hall[kHalls] = {};
  uint8_t n_imu = 0;
  int16_t imu[kMaxImu][3] = {};
};

inline uint16_t crc16(const uint8_t* p, size_t n) {
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= static_cast<uint16_t>(*p++) << 8;
    for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1;
  }
  return c;
}

inline size_t pack(const Frame& f, uint8_t* out) {
  uint8_t* p = out;
  auto u8 = [&](uint8_t v) { *p++ = v; };
  auto u16 = [&](uint16_t v) { *p++ = v & 0xFF, *p++ = v >> 8; };
  u8(0xA5), u8(0x5B), u8(kVersion), u8(f.flags), u16(f.seq), u16(f.t_us & 0xFFFF), u16(f.t_us >> 16);
  for (auto& r : f.touch)
    for (uint16_t v : r) u16(v);
  for (auto& h : f.hall) u16(h.x), u16(h.y), u16(h.z), u8(h.temp >> 2), u8(h.status | (h.temp & 3) << 6);
  const uint8_t n = f.n_imu < kMaxImu ? f.n_imu : kMaxImu;
  u8(n);
  for (int i = 0; i < n; i++)
    for (int16_t v : f.imu[i]) u16(v);
  u16(crc16(out, p - out));
  return p - out;
}

inline bool oddParity(const uint8_t* p, size_t n) {
  uint8_t x = 0;
  while (n--) x ^= *p++;
  x ^= x >> 4, x ^= x >> 2, x ^= x >> 1;
  return x & 1;
}

// TLE493D-W2B6 registers 00H..06H of a 1-byte read. Same map as the discontinued TLI493D-W2BW
// (its user manual V1.10, figure 1; checked against Infineon's driver for both chips).
inline Hall decodeHall(const uint8_t* r, uint8_t lastFrm) {
  auto s12 = [](uint8_t msb, uint8_t lsb) {
    int v = (msb << 4) | (lsb & 0x0F);
    return static_cast<int16_t>(v > 2047 ? v - 4096 : v);
  };
  Hall h{s12(r[0], r[4] >> 4), s12(r[1], r[4]), s12(r[2], r[5]),
         static_cast<uint16_t>(r[3] << 2 | r[5] >> 6), 0};
  auto big = [](int v) { return v > 1230 || v < -1230; };  // 160 mT at 7.7 counts/mT: beyond it the chip is not linear
  if (!oddParity(r, 6) != ((r[6] & 0x80) != 0)) h.status = 2;  // P makes registers 00H..05H odd
  else if ((r[6] & 0x70) != 0x60) h.status = 2;  // both setting parities fine, full range; also catches all FF
  else if ((r[6] & 3) == lastFrm) h.status = 3;  // a new frame number = a finished conversion
  else if (big(h.x) || big(h.y) || big(h.z)) h.status = 4;
  return h;
}

// MOD1 (11H): fuse parity, address bits kept, 1-byte read, no clock stretching, /INT off, master controlled.
inline uint8_t hallMod1(uint8_t variant) {
  uint8_t v = (variant & 3) << 5 | 0x10 | 0x08 | 0x04 | 0x01;
  return oddParity(&v, 1) ? v : v | 0x80;  // 13H bits 7:5 stay 0
}
}  // namespace tip
