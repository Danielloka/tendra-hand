#include "scs_bus.h"

#include <string.h>

bool ScsBus::transact(const uint8_t* pkt, size_t n, uint8_t id) {
  if (n == 0) return false;
  ++transactions_;
  port_.clearInput();
  port_.write(pkt, n);
  if (id == scs::kBroadcastId) return true;  // broadcast: servos never reply

  parser_.reset();
  bool first = true;
  const uint32_t start = port_.micros();
  while (port_.micros() - start < timeout_us_) {
    const int c = port_.read();
    if (c < 0) continue;
    if (!parser_.feed(static_cast<uint8_t>(c))) continue;
    // Skip our own echo: the first frame, byte-for-byte equal to what we sent.
    const bool echo = first && parser_.rawLen() == n - 2 && memcmp(parser_.raw(), pkt + 2, n - 2) == 0;
    first = false;
    if (echo || parser_.id() != id) continue;
    last_error_ = parser_.error();
    return true;
  }
  ++timeouts_;
  return false;
}

bool ScsBus::ping(uint8_t id) { return transact(tx_, scs::buildPing(tx_, id), id); }

bool ScsBus::read(uint8_t id, uint8_t addr, uint8_t* out, uint8_t len) {
  if (id == scs::kBroadcastId) return false;
  if (!transact(tx_, scs::buildRead(tx_, id, addr, len), id)) return false;
  if (parser_.paramCount() != len) return false;
  memcpy(out, parser_.params(), len);
  return true;
}

bool ScsBus::write(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len) {
  return transact(tx_, scs::buildWrite(tx_, id, addr, data, len), id);
}

bool ScsBus::syncWrite(uint8_t addr, uint8_t len, const uint8_t* ids, const uint8_t* data,
                       size_t n) {
  if (n == 0) return true;
  const size_t pkt_len = scs::buildSyncWrite(tx_, addr, len, ids, data, n);
  if (pkt_len == 0) return false;  // too big for one packet
  return transact(tx_, pkt_len, scs::kBroadcastId);
}
