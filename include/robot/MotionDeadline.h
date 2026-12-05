#pragma once

#include <stdint.h>

// Time limit for a motion, measured with millis(). Wraparound-safe.
class MotionDeadline {
public:
  constexpr MotionDeadline(uint32_t startedMs, uint32_t timeoutMs)
      : startedMs_(startedMs), timeoutMs_(timeoutMs) {}

  constexpr bool expired(uint32_t nowMs) const {
    return nowMs - startedMs_ >= timeoutMs_;
  }

  constexpr uint32_t remainingMs(uint32_t nowMs) const {
    return expired(nowMs) ? 0 : timeoutMs_ - (nowMs - startedMs_);
  }

private:
  uint32_t startedMs_;
  uint32_t timeoutMs_;
};
