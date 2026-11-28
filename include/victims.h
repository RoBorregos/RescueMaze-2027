#pragma once

#include "KitDispenser.h"

namespace Victims {
enum class Type { kHarmed, kStable, kUnharmed };

void attend(Type type, KitDispenser::Side side);
}
