#pragma once

#include "hardware/KitDispenser.h"

namespace Victims {
enum class Type { kHarmed, kStable, kUnharmed };

void attend(Type type, KitDispenser::Side side);
} // namespace Victims
