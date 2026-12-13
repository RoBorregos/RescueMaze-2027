#pragma once
#include <Arduino.h>

namespace Pins {
constexpr uint8_t vlxXshut[8] = {0, 1, 2, 23, 22, 40, 39, 38};
// Physical connector VLX5 has no XSHUT, regardless of its position.
constexpr uint8_t vlxWithoutXshut = 5;
constexpr uint8_t i2cSda = 18;
constexpr uint8_t i2cScl = 19;
constexpr uint8_t i2c1Sda = 17;
constexpr uint8_t i2c1Scl = 16;
} // namespace Pins

namespace vlxID {
constexpr uint8_t VLX1 = 1;
constexpr uint8_t VLX2 = 2;
constexpr uint8_t VLX3 = 3;
constexpr uint8_t VLX4 = 4;
constexpr uint8_t VLX5 = 5;
constexpr uint8_t VLX6 = 6;
constexpr uint8_t VLX7 = 7;
constexpr uint8_t VLX8 = 8;
constexpr uint8_t kNone = 0;

// Editable: assign each position to the connector printed on the board.
constexpr uint8_t FL = VLX3;  // Front left
constexpr uint8_t FR = kNone;  // Front right
constexpr uint8_t RF = VLX8;  // Right side, front
constexpr uint8_t RB = kNone; // Right side, back
constexpr uint8_t LF = VLX1;  // Left side, front
constexpr uint8_t LB = kNone; // Left side, back
constexpr uint8_t BL = VLX7;  // Back left
constexpr uint8_t BR = kNone; // Back right

// Sensor slots used by wall detection and movement.
constexpr uint8_t frontLeft = 3;
constexpr uint8_t frontRight = 0;
constexpr uint8_t rightFront = 4;
constexpr uint8_t rightBack = 5;
constexpr uint8_t leftFront = 2;
constexpr uint8_t leftBack = 6;
constexpr uint8_t backLeft = 1;
constexpr uint8_t backRight = 7;
constexpr uint8_t connectors[] = {FR, BL, LF, FL, RF, RB, LB, BR};

constexpr bool validConnectorMap() {
  uint16_t used = 0;
  for (uint8_t connector : connectors) {
    if (connector == kNone) continue;
    if (connector < VLX1 || connector > VLX8) return false;
    const uint16_t bit = 1u << (connector - 1);
    if (used & bit) return false;
    used |= bit;
  }
  return true;
}
static_assert(validConnectorMap(), "Assign each installed VLX a distinct connector VLX1-VLX8.");
// One front sensor is enough: front-reference and centering use whichever front VLX is installed.
static_assert((FL || FR) && RF && LF && BL,
              "navigation needs one front sensor (FL or FR) plus RF, LF and BL assigned.");
} // namespace vlxID
