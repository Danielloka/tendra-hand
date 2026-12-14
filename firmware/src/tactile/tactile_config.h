// Pins and limits of the tactile bench (env `tactile_bench`). This firmware drives NO motor pin.
//
// I2C pins: ESP32-S3 has two controllers (Wire, Wire1); any GPIO can be SDA/SCL.
//   Wire  : SDA = GPIO 8,  SCL = GPIO 9     (the Arduino default I2C pair on the S3 DevKitC)
//   Wire1 : SDA = GPIO 10, SCL = GPIO 11    (second port, for splitting fingers later)
// Clash check against the other pin maps (firmware/CLAUDE.md):
//   hand_v1_servo uses only GPIO 17/18 (servo UART)  -> no clash.
//   tendra_s3 (V0) uses 8, 9, 10, 11 as stepper outputs (and nearly every other pin: the only
//   free GPIOs are 3 (strapping) and 44 (UART0 RX)) -> V0 CLASHES. Unplug the V0 ULN2003 boards
//   before connecting I2C: a ULN2003 input on SDA/SCL would pull the line and could energise a coil.
// Wire1 is NOT started by this firmware; GPIO 10/11 are only reserved for it.
// Variant for a V0 board (only GPIO 3 and 44 are free there): -DTACTILE_SDA=3 -DTACTILE_SCL=44.
//   For a bare V0 board only. GPIO 3 is a strapping pin (JTAG source): untested. On a DevKitC GPIO 44
//   is driven by the USB-UART bridge, so do not use this variant there.
// Override with -DTACTILE_SDA=.. -DTACTILE_SCL=.. in platformio.ini if needed.
#pragma once

#include <stdint.h>

#ifndef TACTILE_SDA
#define TACTILE_SDA 8
#endif
#ifndef TACTILE_SCL
#define TACTILE_SCL 9
#endif
#ifndef TACTILE_SDA1
#define TACTILE_SDA1 10
#endif
#ifndef TACTILE_SCL1
#define TACTILE_SCL1 11
#endif

namespace tactile {
constexpr uint32_t kI2cHz = 400000;      // the MLX90393 maximum
constexpr uint8_t kMuxAddr = 0x70;       // TCA9548A with A0..A2 = GND
constexpr uint8_t kScanFirst = 0x0C;     // MLX90393 addresses: 0x0C-0x13 (QFN, -011/-012),
constexpr uint8_t kScanLast = 0x1B;      //   0x14-0x17 (-013), 0x18-0x1B (-014, Adafruit 4022 = 0x18)
constexpr uint32_t kBaud = 921600;       // ignored by native USB CDC, kept for tools
constexpr const char* kFirmwareVersion = "tactile_bench 0.2.0";
}  // namespace tactile
