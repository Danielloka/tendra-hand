// Host test of the fingertip frame and the Hall decoding (no hardware). Prints the golden frame used by
// software/tests/test_fingertip.py. Run from firmware/:
//   uvx --from ziglang python -m ziglang c++ -std=c++17 -O2 -w -Isrc/fingertip test/host/test_tip_frame.cpp -o .pio/test_tip_frame.exe && .pio/test_tip_frame.exe
#include <stdio.h>

#include "tip_frame.h"

static int bad = 0;
#define CHECK(x) \
  if (!(x)) bad++, printf("FAIL line %d: %s\n", __LINE__, #x)

int main() {
  static tip::Frame f;
  f.flags = 2, f.seq = 513, f.t_us = 70000;
  for (int i = 0; i < 11; i++)
    for (int j = 0; j < 8; j++) f.touch[i][j] = 100 * i + j;
  for (int k = 0; k < 4; k++) f.hall[k] = {(int16_t)(-100 - k), (int16_t)(200 + k), (int16_t)(-2048 + k), (uint16_t)(295 + k), (uint8_t)k};
  f.n_imu = 2;
  for (int k = 0; k < 2; k++)
    for (int a = 0; a < 3; a++) f.imu[k][a] = -1000 * k + a;
  static uint8_t b[tip::kMaxFrame];
  const size_t n = tip::pack(f, b);
  CHECK(n == tip::kFixed + 12 + 2);
  f.n_imu = 200;  // too many: cut off, no overflow
  static uint8_t c[tip::kMaxFrame];
  CHECK(tip::pack(f, c) == tip::kMaxFrame);
  // Hall: x = -1 (FFF), y = +291 (123), z = -2048 (800), parity flags fine, frame counter 2
  uint8_t r[7] = {0xFF, 0x12, 0x80, 0x49, 0xF3, 0xC0, 0x60 | 2};
  if (!tip::oddParity(r, 6)) r[6] |= 0x80;
  tip::Hall h = tip::decodeHall(r, 1);
  CHECK(h.x == -1 && h.y == 0x123 && h.z == -2048 && h.status == 4 && h.temp == 295);  // z is at the end of the range
  CHECK(tip::decodeHall(r, 2).status == 3);                            // same frame counter = old sample
  r[0] ^= 1;
  CHECK(tip::decodeHall(r, 1).status == 2);  // one flipped bit
  uint8_t ff[7] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  CHECK(tip::decodeHall(ff, 0).status == 2);  // a silent bus is not a reading
  for (int v = 0; v < 4; v++) {
    uint8_t m = tip::hallMod1(v);
    CHECK(tip::oddParity(&m, 1) && ((m >> 5) & 3) == v && (m & 0x1F) == 0x1D);
  }
  for (size_t i = 0; i < n; i++) printf("%02x", b[i]);
  printf("\n%s\n", bad ? "FAILED" : "ok");
  return bad;
}
