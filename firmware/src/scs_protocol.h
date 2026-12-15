// Feetech serial-bus protocol ("SCS protocol", shared by the SCS, STS and HLS servo families):
// packets, checksum, parser. Register maps are per servo family: the HLS3606M one is in
// hls_protocol.h (the old SCS0009 map is in firmware/archive/scs0009_v1/).
//
// Written from the protocol description (Feetech memory tables + the official FTServo_Arduino
// library, read for reference only; no code copied).
//
// Instruction packet:  FF FF  ID  LEN  INSTR  P1 .. Pn  CHK      LEN = n + 2
// Status (reply):      FF FF  ID  LEN  ERROR  P1 .. Pn  CHK      LEN = n + 2
// CHK = ~(ID + LEN + INSTR/ERROR + P1 + .. + Pn) & 0xFF
//
// Byte order of 16-bit registers differs per family (SCS: big-endian; STS/HLS: little-endian), so
// this file never interprets register contents.
//
// Pure C++ with no Arduino dependencies, so it is unit-tested on the PC (test/host/).
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace scs {

constexpr uint8_t kBroadcastId = 0xFE;
constexpr uint8_t kMaxId = 0xFD;

// Instructions.
constexpr uint8_t kInstPing = 0x01;
constexpr uint8_t kInstRead = 0x02;
constexpr uint8_t kInstWrite = 0x03;
constexpr uint8_t kInstSyncWrite = 0x83;

// Largest packet we build or accept (a sync write of 20 servos x 7 bytes + overhead fits: 168).
constexpr size_t kMaxPacket = 200;

inline uint8_t checksum(const uint8_t* body, size_t n) {
  // body = ID, LEN, INSTR/ERROR, params (everything between the FF FF header and the checksum).
  uint32_t sum = 0;
  for (size_t i = 0; i < n; ++i) sum += body[i];
  return static_cast<uint8_t>(~sum);
}

// Sign-magnitude decoding used by Feetech feedback registers (bit `sign_bit` = negative).
inline int16_t signMag(uint16_t raw, int sign_bit) {
  const uint16_t mag = raw & static_cast<uint16_t>((1u << sign_bit) - 1);
  return (raw & (1u << sign_bit)) ? -static_cast<int16_t>(mag) : static_cast<int16_t>(mag);
}

// Builds one instruction packet into `out` (capacity kMaxPacket). Returns its length, 0 on error.
inline size_t buildPacket(uint8_t* out, uint8_t id, uint8_t instr, const uint8_t* params,
                          size_t n_params) {
  if (n_params + 6 > kMaxPacket) return 0;
  out[0] = 0xFF;
  out[1] = 0xFF;
  out[2] = id;
  out[3] = static_cast<uint8_t>(n_params + 2);
  out[4] = instr;
  for (size_t i = 0; i < n_params; ++i) out[5 + i] = params[i];
  out[5 + n_params] = checksum(out + 2, n_params + 3);
  return n_params + 6;
}

inline size_t buildPing(uint8_t* out, uint8_t id) { return buildPacket(out, id, kInstPing, nullptr, 0); }

inline size_t buildRead(uint8_t* out, uint8_t id, uint8_t addr, uint8_t len) {
  const uint8_t p[2] = {addr, len};
  return buildPacket(out, id, kInstRead, p, 2);
}

inline size_t buildWrite(uint8_t* out, uint8_t id, uint8_t addr, const uint8_t* data, size_t len) {
  uint8_t p[kMaxPacket];
  if (len + 1 > sizeof(p)) return 0;
  p[0] = addr;
  for (size_t i = 0; i < len; ++i) p[1 + i] = data[i];
  return buildPacket(out, id, kInstWrite, p, len + 1);
}

// SYNC WRITE to broadcast: FF FF FE LEN 83 addr len [id d1..dlen] x n CHK,  LEN = (len+1)*n + 4.
// `data` holds n blocks of `len` bytes, in the same order as `ids`.
inline size_t buildSyncWrite(uint8_t* out, uint8_t addr, uint8_t len, const uint8_t* ids,
                             const uint8_t* data, size_t n) {
  uint8_t p[kMaxPacket];
  const size_t n_params = 2 + n * (len + 1u);
  if (n_params + 6 > kMaxPacket) return 0;
  p[0] = addr;
  p[1] = len;
  size_t k = 2;
  for (size_t s = 0; s < n; ++s) {
    p[k++] = ids[s];
    for (size_t i = 0; i < len; ++i) p[k++] = data[s * len + i];
  }
  return buildPacket(out, kBroadcastId, kInstSyncWrite, p, n_params);
}

// Incremental status-packet parser: feed bytes one at a time; returns true when a complete frame
// with a valid checksum is available in id()/error()/params(). Resynchronises on garbage.
class Parser {
 public:
  void reset() { state_ = 0; }

  bool feed(uint8_t b) {
    switch (state_) {
      case 0:  // want first FF
        if (b == 0xFF) state_ = 1;
        return false;
      case 1:  // want second FF
        state_ = (b == 0xFF) ? 2 : 0;
        return false;
      case 2:  // ID (a third FF is tolerated as part of the header)
        if (b == 0xFF) return false;
        frame_[0] = b;
        state_ = 3;
        return false;
      case 3:  // LEN
        if (b < 2 || b + 4u > kMaxPacket) {
          state_ = (b == 0xFF) ? 1 : 0;
          ++bad_frames_;
          return false;
        }
        frame_[1] = b;
        got_ = 0;
        state_ = 4;
        return false;
      default: {  // ERROR/INSTR, params, checksum: LEN bytes in total
        frame_[2 + got_++] = b;
        if (got_ < frame_[1]) return false;
        state_ = 0;
        const size_t body = 1u + frame_[1];  // ID, LEN, ERROR, params (without checksum)
        if (checksum(frame_, body) != frame_[body]) {
          ++bad_frames_;
          return false;
        }
        return true;
      }
    }
  }

  uint8_t id() const { return frame_[0]; }
  uint8_t error() const { return frame_[2]; }  // INSTR when the frame is an echoed request
  const uint8_t* params() const { return frame_ + 3; }
  size_t paramCount() const { return frame_[1] - 2u; }
  uint32_t badFrames() const { return bad_frames_; }
  // Frame bytes without the FF FF header (ID, LEN, ERROR, params, CHK).
  const uint8_t* raw() const { return frame_; }
  size_t rawLen() const { return frame_[1] + 2u; }

 private:
  uint8_t frame_[kMaxPacket];
  uint8_t state_ = 0;
  size_t got_ = 0;
  uint32_t bad_frames_ = 0;
};

}  // namespace scs
