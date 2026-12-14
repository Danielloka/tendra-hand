// PC-side test for src/tactile/tactile_frame.h. Prints the golden frame that
// software/tests/test_tactile.py must decode identically (same bytes = same protocol).
//
// Run from firmware/:
//   uvx --from ziglang python -m ziglang c++ -std=c++17 -O2 -w -Isrc/tactile test/host/test_tactile_frame.cpp -o .pio/test_tactile_frame.exe && .pio/test_tactile_frame.exe
#include <cstdio>

#include "tactile_frame.h"

int main() {
  const uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  if (tactile::crc16(check, 9) != 0x29B1) { std::puts("FAIL crc check value"); return 1; }

  tactile::ChipSample c[2];
  c[0] = {tactile::kNoMux, 0x0C, 0x00, 100, -200, 300};
  c[1] = {tactile::kNoMux, 0x10, tactile::kStatusFail, 0, 0, 0};
  uint8_t buf[tactile::kMaxFrameBytes];
  size_t n = tactile::encodeFrame(buf, 7, 123456, 0x00, 0x08, c, 2);
  if (n != tactile::kHeaderBytes + 2 * tactile::kChipBytes + tactile::kCrcBytes) { std::puts("FAIL len"); return 1; }
  if (tactile::encodeFrame(buf, 0, 0, 0, 0, c, tactile::kMaxChips + 1) != 0) { std::puts("FAIL max"); return 1; }
  n = tactile::encodeFrame(buf, 7, 123456, 0x00, 0x08, c, 2);
  std::printf("GOLDEN ");
  for (size_t i = 0; i < n; ++i) std::printf("%02x", buf[i]);
  std::printf("\nOK\n");
  return 0;
}
