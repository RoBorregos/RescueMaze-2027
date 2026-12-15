#pragma once

#include <stdint.h>

namespace KitDispenser {
enum class Side : uint8_t { kNone, kLeft, kRight };

void begin();
void dispense(Side side, uint8_t count);
void centerServo(Side side);
} // namespace KitDispenser
