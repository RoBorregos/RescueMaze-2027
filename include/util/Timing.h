#pragma once

#include <Arduino.h>

namespace Timing {
// Checks shouldAbort() on every pass and returns false as soon as it is true.
template <typename AbortCondition>
bool waitMs(uint32_t durationMs, AbortCondition shouldAbort) {
    const uint32_t startedMs = millis();
    while (millis() - startedMs < durationMs) {
        if (shouldAbort()) return false;
        yield();
    }
    return true;
}

// Waits for durationMs with no abort condition; behaves like delay().
inline void waitMs(uint32_t durationMs) {
    waitMs(durationMs, [] { return false; });
}
} // namespace Timing
