#include "mlx90393.h"

namespace {
constexpr uint8_t CMD_NOP = 0x00, CMD_SB = 0x10, CMD_SM = 0x30, CMD_RM = 0x40, CMD_RR = 0x50,
                  CMD_WR = 0x60, CMD_EX = 0x80, CMD_RT = 0xF0;
constexpr uint8_t ZYXT = 0x0E;  // measure X, Y, Z (not T)
constexpr uint8_t REG_GAIN = 0x00, REG_RES = 0x02;

// uT/LSB, [gain 0..7][res 0..3], HALLCONF = 0xC. Datasheet MLX90393 rev 012 table 18.
const float kSensXY[8][4] = {
    {0.751f, 1.502f, 3.004f, 6.009f}, {0.601f, 1.202f, 2.403f, 4.840f},
    {0.451f, 0.901f, 1.803f, 3.605f}, {0.376f, 0.751f, 1.502f, 3.004f},
    {0.300f, 0.601f, 1.202f, 2.403f}, {0.250f, 0.501f, 1.001f, 2.003f},
    {0.200f, 0.401f, 0.801f, 1.602f}, {0.150f, 0.300f, 0.601f, 1.202f}};
const float kSensZ[8][4] = {
    {1.210f, 2.420f, 4.840f, 9.680f}, {0.968f, 1.936f, 3.872f, 7.744f},
    {0.726f, 1.452f, 2.904f, 5.808f}, {0.605f, 1.210f, 2.420f, 4.840f},
    {0.484f, 0.968f, 1.936f, 3.872f}, {0.403f, 0.807f, 1.613f, 3.227f},
    {0.323f, 0.645f, 1.291f, 2.581f}, {0.242f, 0.484f, 0.968f, 1.936f}};
}  // namespace

float Mlx90393::sensitivityXY(uint8_t g, uint8_t r) { return kSensXY[g & 7][r & 3]; }
float Mlx90393::sensitivityZ(uint8_t g, uint8_t r) { return kSensZ[g & 7][r & 3]; }

// Typical TCONV(TXYZ) in ms, [DIG_FILT][OSR], OSR2 = 0 (datasheet rev 012 table 19).
static const float kTconvMs[8][4] = {
    {1.27f, 1.84f, 3.00f, 5.30f},    {1.46f, 2.23f, 3.76f, 6.84f},
    {1.84f, 3.00f, 5.30f, 9.91f},    {2.61f, 4.53f, 8.37f, 16.05f},
    {4.15f, 7.60f, 14.52f, 28.34f},  {7.22f, 13.75f, 26.80f, 52.92f},
    {13.36f, 26.04f, 51.38f, 102.07f}, {25.65f, 50.61f, 100.53f, 200.37f}};

uint32_t Mlx90393::conversionUs(uint8_t osr, uint8_t filt) {
  return static_cast<uint32_t>(kTconvMs[filt & 7][osr & 3] * 1050.0f);  // +5 % margin
}

bool Mlx90393::validCombo(uint8_t osr, uint8_t filt) {
  if (osr > 3 || filt > 7) return false;
  return !((filt == 0 && osr <= 1) || (filt == 1 && osr == 0));
}

// One I2C transaction: write the command bytes, then read nRx bytes (the first is the status).
bool Mlx90393::transfer(const uint8_t* cmd, uint8_t nCmd, uint8_t* rx, uint8_t nRx, bool errorIsFail) {
  wire_->beginTransmission(addr_);
  wire_->write(cmd, nCmd);
  if (wire_->endTransmission() != 0) {
    ++nackErrors;
    return false;
  }
  if (wire_->requestFrom(addr_, nRx) != nRx) {
    ++shortReads;
    while (wire_->available()) wire_->read();
    return false;
  }
  for (uint8_t i = 0; i < nRx; ++i) rx[i] = wire_->read();
  if (rx[0] & kError) {  // command rejected, memory error, or (RM only) data not ready
    if (!errorIsFail) return true;  // the caller decides (RM: see readMeasurement)
    ++chipErrors;
    return false;
  }
  return true;
}

bool Mlx90393::present() {
  uint8_t cmd = CMD_NOP, st;
  return transfer(&cmd, 1, &st, 1);
}

bool Mlx90393::exitMode() {
  uint8_t cmd = CMD_EX, st;
  return transfer(&cmd, 1, &st, 1);
}

bool Mlx90393::reset() {
  uint8_t cmd = CMD_EX, st;
  transfer(&cmd, 1, &st, 1);  // must leave burst/wake-up mode before RT is accepted
  delay(1);
  cmd = CMD_RT;
  bool ok = transfer(&cmd, 1, &st, 1);
  delay(2);  // TPOR/reset completion up to 1.5 ms (datasheet table 8)
  // Datasheet 15.2: the reply to RT has the RS bit set ("the RT is going to be performed").
  return ok && (st & kReset);
}

bool Mlx90393::writeRegister(uint8_t reg, uint16_t value) {
  uint8_t cmd[4] = {CMD_WR, static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value & 0xFF),
                    static_cast<uint8_t>(reg << 2)};
  uint8_t st;
  return transfer(cmd, 4, &st, 1);
}

bool Mlx90393::readRegister(uint8_t reg, uint16_t& value) {
  uint8_t cmd[2] = {CMD_RR, static_cast<uint8_t>(reg << 2)}, rx[3];
  if (!transfer(cmd, 2, rx, 3)) return false;
  value = (static_cast<uint16_t>(rx[1]) << 8) | rx[2];
  return true;
}

// Registers: 0x00 bits 6:4 GAIN_SEL (keep HALLCONF); 0x02 bits 12:11 OSR2, 10:9 RES_Z, 8:7 RES_Y,
// 6:5 RES_X, 4:2 DIG_FILT, 1:0 OSR. Read-modify-write so unrelated bits keep their values.
bool Mlx90393::configure(const Config& c) {
  if (!validCombo(c.osr, c.filt) || c.gain > 7 || c.res > 1) return false;
  exitMode();
  uint16_t r0, r2;
  if (!readRegister(REG_GAIN, r0) || !readRegister(REG_RES, r2)) return false;
  r0 = (r0 & ~(0x7 << 4)) | ((c.gain & 7) << 4);
  const uint16_t res = c.res & 3;
  const uint16_t mask2 = (0x3 << 9) | (0x3 << 7) | (0x3 << 5) | (0x7 << 2) | 0x3 | (0x3 << 11);
  r2 = (r2 & ~mask2) | (res << 9) | (res << 7) | (res << 5) | ((c.filt & 7) << 2) | (c.osr & 3);
  if (!writeRegister(REG_GAIN, r0) || !writeRegister(REG_RES, r2)) return false;
  uint16_t b0, b2;
  return readRegister(REG_GAIN, b0) && readRegister(REG_RES, b2) && b0 == r0 && b2 == r2;
}

bool Mlx90393::startBurst() {
  uint8_t cmd = CMD_SB | ZYXT, st;
  return transfer(&cmd, 1, &st, 1);
}

bool Mlx90393::startSingle() {
  uint8_t cmd = CMD_SM | ZYXT, st;
  return transfer(&cmd, 1, &st, 1);
}

bool Mlx90393::readMeasurement(Raw& out) {
  uint8_t cmd = CMD_RM | ZYXT, rx[7];
  if (!transfer(&cmd, 1, rx, 7, false)) return false;
  out.status = rx[0];
  if (rx[0] & kError) {
    // Datasheet 15.2: ERROR is also set when data is read while DRDY is low, i.e. in burst mode
    // we polled faster than the chip converts. Keep the previous values, count it, report the bit.
    ++notReady;
    return true;
  }
  out.x = static_cast<int16_t>((rx[1] << 8) | rx[2]);
  out.y = static_cast<int16_t>((rx[3] << 8) | rx[4]);
  out.z = static_cast<int16_t>((rx[5] << 8) | rx[6]);
  return true;
}
