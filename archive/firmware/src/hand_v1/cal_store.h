// Calibration kept in the ESP32's flash (NVS): one blob with a magic number, a format version, the
// joint count and a CRC-32, so a blob from another firmware, a half-written one or a different hand
// is never applied: the header defaults are used instead (and `I` / `C` say so).
//
// The supply budget (G) is deliberately NOT stored: a budget saved for a big supply must never
// come back on the 3 A bench adapter. Set it after every boot (RealHand does).
//
// The blob itself is pure C++ (unit-tested on the PC). CalStorage is the flash backend: main.cpp
// implements it with Preferences; tests use a RAM one.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "config_v1.h"

struct StoredJoint {
  int16_t zero_ticks;
  uint8_t invert;
  uint8_t zero_set;
  uint8_t dir_set;
  uint8_t reserved[3];  // explicit padding (the CRC covers raw bytes)
  float ticks_per_rad;
  float torque_ma;
  float max_vel;
  float max_acc;
};

struct StoredCal {
  static constexpr uint32_t kMagic = 0x54484C53;  // "THLS"
  static constexpr uint16_t kVersion = 3;  // 3: new drum radii (2026-12-26), older ones would overtravel
  uint32_t magic;
  uint16_t version;
  uint16_t num_joints;
  StoredJoint joints[kNumJoints];
  uint32_t crc;  // over every byte before it
};

inline uint32_t crc32(const uint8_t* p, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; ++i) {
    c ^= p[i];
    for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

inline uint32_t calCrc(const StoredCal& s) {
  return crc32(reinterpret_cast<const uint8_t*>(&s), offsetof(StoredCal, crc));
}

inline void sealCal(StoredCal& s) {
  s.magic = StoredCal::kMagic;
  s.version = StoredCal::kVersion;
  s.num_joints = kNumJoints;
  s.crc = calCrc(s);
}

inline bool calValid(const StoredCal& s) {
  return s.magic == StoredCal::kMagic && s.version == StoredCal::kVersion &&
         s.num_joints == kNumJoints && s.crc == calCrc(s);
}

class CalStorage {
 public:
  virtual ~CalStorage() = default;
  virtual bool load(StoredCal& out) = 0;  // false: nothing stored (or unreadable)
  virtual bool save(const StoredCal& in) = 0;
  virtual bool erase() = 0;
};
