#pragma once

#include "Pins_ID.h"
#include "config.h"

struct EncoderHealthUpdate {
  uint8_t excluded = 0; // Wheels removed from measurement in this window.
  uint8_t restored = 0; // Excluded wheels that measured progress again.
  bool stalled = false; // No powered wheel advanced: the chassis is blocked, not an encoder fault.
};

// Judge encoders by wheel progress over a window.
// A wheel is excluded only while other wheels still move, and it returns when it measures again.
class EncoderHealth {
private:
  static constexpr uint8_t kLeftMask = (1u << MotorID::kFrontLeft) | (1u << MotorID::kBackLeft);
  static constexpr uint8_t kRightMask = (1u << MotorID::kFrontRight) | (1u << MotorID::kBackRight);
  static constexpr uint32_t kMinProgressTicks =
      static_cast<uint32_t>(EncoderConfig::kMinProgressCm / Geometry::kCmPerRisingTick);

  uint8_t failed_ = 0;
  uint32_t windowTicks_[MotorID::kCount] = {};
  uint32_t windowStartMs_ = 0;
  uint32_t windowMs_ = EncoderConfig::kInitialProgressWindowMs;
  bool watching_ = false;
  uint8_t sideLossWindows_ = 0;

  void startWindow(const uint32_t (&ticks)[MotorID::kCount], uint32_t now, uint32_t windowMs) {
    for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel)
      windowTicks_[wheel] = ticks[wheel];
    windowStartMs_ = now;
    windowMs_ = windowMs;
    watching_ = true;
  }

  template <typename Sample>
  float sideAverage(const Sample *values, uint8_t front, uint8_t back) const {
    if (failed(front))
      return failed(back) ? 0 : values[back];
    if (failed(back))
      return values[front];
    return (values[front] + values[back]) / 2.0f;
  }

public:
  static uint8_t partner(uint8_t wheel) {
    constexpr uint8_t partners[] = {
        MotorID::kBackLeft,
        MotorID::kBackRight,
        MotorID::kFrontLeft,
        MotorID::kFrontRight,
    };
    return partners[wheel];
  }

  // ticks: total channel A edges per wheel. pwm: commanded magnitude per wheel.
  EncoderHealthUpdate update(const uint32_t (&ticks)[MotorID::kCount],
                             const uint16_t (&pwm)[MotorID::kCount], uint32_t now) {
    EncoderHealthUpdate result;
    uint8_t powered = 0;
    for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel) {
      if (pwm[wheel] >= EncoderConfig::kWatchPwm)
        powered |= 1u << wheel;
    }
    if (powered == 0) {
      // A stop or a settling pause gives the next start the longer initial window.
      watching_ = false;
      return result;
    }
    if (!watching_) {
      startWindow(ticks, now, EncoderConfig::kInitialProgressWindowMs);
      return result;
    }
    if (now - windowStartMs_ < windowMs_)
      return result;

    uint8_t moved = 0;
    for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel) {
      if ((powered & (1u << wheel)) && ticks[wheel] - windowTicks_[wheel] >= kMinProgressTicks) {
        moved |= 1u << wheel;
      }
    }
    // An excluded encoder comes back only in the first window of a motion.
    if (windowMs_ == EncoderConfig::kInitialProgressWindowMs) {
      result.restored = failed_ & moved;
      failed_ &= ~result.restored;
    }

    const uint8_t stalledWheels = powered & ~moved & ~failed_;
    if (moved == 0) {
      result.stalled = true;
    } else if (stalledWheels != 0) {
      const uint8_t remainingFailed = failed_ | stalledWheels;
      const bool sideLost = (remainingFailed & kLeftMask) == kLeftMask ||
                            (remainingFailed & kRightMask) == kRightMask;
      // Losing a whole side may be a blocked side; confirm it in a second window first.
      if (sideLost && ++sideLossWindows_ < EncoderConfig::kSideLossWindows) {
        result.stalled = true;
      } else {
        failed_ = remainingFailed;
        result.excluded = stalledWheels;
        sideLossWindows_ = 0;
      }
    } else {
      sideLossWindows_ = 0;
    }
    startWindow(ticks, now, EncoderConfig::kProgressWindowMs);
    return result;
  }

  bool failed(uint8_t wheel) const { return failed_ & (1u << wheel); }

  bool hasLeftFeedback() const { return (failed_ & kLeftMask) != kLeftMask; }

  bool hasRightFeedback() const { return (failed_ & kRightMask) != kRightMask; }

  bool hasFeedbackOnBothSides() const { return hasLeftFeedback() && hasRightFeedback(); }

  bool hasFeedback() const { return hasLeftFeedback() || hasRightFeedback(); }

  template <typename Sample> float leftAverage(const Sample *values) const {
    return sideAverage(values, MotorID::kFrontLeft, MotorID::kBackLeft);
  }

  template <typename Sample> float rightAverage(const Sample *values) const {
    return sideAverage(values, MotorID::kFrontRight, MotorID::kBackRight);
  }

  template <typename Sample> float average(const Sample *values) const {
    const int sides = int(hasLeftFeedback()) + int(hasRightFeedback());
    return sides ? (leftAverage(values) + rightAverage(values)) / sides : 0.0f;
  }

  void endMotion() {
    watching_ = false;
    sideLossWindows_ = 0;
  }
};
