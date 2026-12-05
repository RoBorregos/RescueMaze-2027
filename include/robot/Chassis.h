#pragma once

#include "robot/EncoderHealth.h"
#include "util/PID.h"
#include "config.h"
#include "hardware/motor.h"
#include <Arduino.h>

// Wheel speed target in PID ticks for a move with remainingCm left: slows down near the end.
inline float advancePidTarget(float remainingCm) {
  return Control::toWheelPidTicks(constrain(Motion::kDecelGain * remainingCm,
                                           Motion::kMinSpeedCmS, MazeConfig::kTravelSpeedCmS));
}

// The four wheels: direction, per-wheel speed PID, encoder health and travelled distance.
// Knows nothing about heading, walls or the maze.
class Chassis {
public:
  static constexpr float kMinSpeedForward = Control::toWheelPidTicks(Motion::kMinSpeedCmS);
  static constexpr float kMaxSpeedForward = Control::toWheelPidTicks(MazeConfig::kTravelSpeedCmS);

  // Public for the encoder interrupts.
  Motor motor[MotorID::kCount];
  bool inMotion = false;

  void setup();

  // Updates encoder health; stops the robot and returns false when no encoder measures.
  bool checkEncoderHealth();
  // Returns and clears a stall reported since the last call.
  bool consumeStall();
  const EncoderHealth &health() const { return health_; }

  // Speed control: targets are in encoder ticks per Control::kEncoderSpeedWindowMs.
  void pidWheel(float targetSpeed, uint8_t wheel, bool turning = false);
  // Same target on every wheel, for turns in place.
  void pidAllWheels(float targetSpeed);
  void setSpeed(uint16_t pwm);

  // Wheel directions.
  void setAhead();
  void setBack();
  void setLeft();
  void setRight();
  void stop();
  // Starts a turn: the next turn PID update waits for a fresh speed sample on every wheel.
  void markTurnSpeedSamples();

  // Travel since the last resetTicks().
  void resetTicks();
  double averageTicks();
  float distanceCm();
  // Heading change in degrees implied by the wheel travel since startTicks.
  float encoderTurnDegrees(const int *startTicks);
  void readTicks(int (&ticks)[MotorID::kCount]);

private:
  PID wheelPid_[MotorID::kCount];
  EncoderHealth health_;
  float wheelPwm_[MotorID::kCount] = {};
  uint32_t turnSpeedSampleMs_[MotorID::kCount] = {};
  bool stallDetected_ = false;
};
