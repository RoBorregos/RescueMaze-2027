#include "robot/MotionDeadline.h"
#include "hardware/display.h"
#include "robot/Robot.h"

bool Robot::detectRamp() {
  const float pitchDegrees = bno.getOrientationY();
  if (fabsf(pitchDegrees) > Motion::kSlopeAngleDegrees)
    slope = true;
  return fabsf(pitchDegrees) >= kMinRampOrientation;
}

Robot::RampResult Robot::ramp(const MotionDeadline &deadline) {
  const auto abortRamp = [this, &deadline]() {
    stop();
    resetTicks();
    rampState = RampState::kNone;
    rampRealignmentPending_ = true;
    return deadline.expired(millis()) ? RampResult::kTimedOut : RampResult::kInterrupted;
  };
  if (deadline.expired(millis()))
    return abortRamp();
  resetTicks();
  motors.setAhead();
  // Run the ramp control once per kRampPidPeriodMs without blocking; the side correction is held
  // between PID updates instead of dropping to zero.
  uint32_t lastControlMs = millis() - Control::kRampPidPeriodMs;
  float error = 0.0f;
  rampUpPID.reset();
  while (true) {
    if (deadline.expired(millis()) || buttonPressed)
      return abortRamp();
    const uint32_t now = millis();
    if (now - lastControlMs < Control::kRampPidPeriodMs) {
      yield();
      continue;
    }
    lastControlMs = now;
    if (!(bno.getOrientationY() > Motion::kSlopeAngleDegrees) || !motors.checkEncoderHealth())
      break;
    vlx[vlxID::rightFront].getDistance();
    vlx[vlxID::leftFront].getDistance();
    if (motors.health().hasFeedbackOnBothSides() &&
        (vlx[vlxID::rightFront].distance < MazeConfig::kRampWallDistanceCm &&
         vlx[vlxID::leftFront].distance < MazeConfig::kRampWallDistanceCm) &&
        (vlx[vlxID::rightFront].distance < MazeConfig::kLateralClearanceCm ||
         vlx[vlxID::leftFront].distance < MazeConfig::kLateralClearanceCm)) {
      double output = 0.0;
      if (rampUpPID.tryCalculate(
              0, (vlx[vlxID::rightFront].distance - vlx[vlxID::leftFront].distance), output)) {
        error = constrain(output, -Control::kRampUpCorrectionMax, Control::kRampUpCorrectionMax);
      }
      motors.pidWheel(Control::kRampUpSpeedTicks - error, MotorID::kFrontLeft);
      motors.pidWheel(Control::kRampUpSpeedTicks - error, MotorID::kBackLeft);
      motors.pidWheel(Control::kRampUpSpeedTicks + error, MotorID::kFrontRight);
      motors.pidWheel(Control::kRampUpSpeedTicks + error, MotorID::kBackRight);
    } else {
      // Without both side walls, drop the held correction and restart the side PID.
      error = 0.0f;
      rampUpPID.reset();
      if (!driveStraight(Control::kRampUpSpeedTicks, true))
        return abortRamp();
    }
    const bool enteringRampUp = rampState != RampState::kUp;
    rampState = RampState::kUp;
    if (Debug::kDebugMotion && enteringRampUp)
      Display::print("Ramp up");
  }
  error = 0.0f;
  rampDownPID.reset();
  while (true) {
    if (deadline.expired(millis()) || buttonPressed)
      return abortRamp();
    const uint32_t now = millis();
    if (now - lastControlMs < Control::kRampPidPeriodMs) {
      yield();
      continue;
    }
    lastControlMs = now;
    if (!(bno.getOrientationY() < -Motion::kSlopeAngleDegrees) || !motors.checkEncoderHealth())
      break;
    vlx[vlxID::rightFront].getDistance();
    vlx[vlxID::leftFront].getDistance();
    if (motors.health().hasFeedbackOnBothSides() &&
        (vlx[vlxID::rightFront].distance < MazeConfig::kRampWallDistanceCm &&
         vlx[vlxID::leftFront].distance < MazeConfig::kRampWallDistanceCm) &&
        (vlx[vlxID::rightFront].distance < MazeConfig::kLateralClearanceCm ||
         vlx[vlxID::leftFront].distance < MazeConfig::kLateralClearanceCm)) {
      double output = 0.0;
      if (rampDownPID.tryCalculate(
              0, (vlx[vlxID::rightFront].distance - vlx[vlxID::leftFront].distance), output)) {
        error =
            constrain(output, -Control::kRampDownCorrectionMax, Control::kRampDownCorrectionMax);
      }
      motors.pidWheel(Control::kRampDownSpeedTicks - error, MotorID::kFrontLeft);
      motors.pidWheel(Control::kRampDownSpeedTicks - error, MotorID::kBackLeft);
      motors.pidWheel(Control::kRampDownSpeedTicks + error, MotorID::kFrontRight);
      motors.pidWheel(Control::kRampDownSpeedTicks + error, MotorID::kBackRight);
    } else {
      error = 0.0f;
      rampDownPID.reset();
      if (!driveStraight(Control::kRampDownSpeedTicks, true))
        return abortRamp();
    }
    rampState = RampState::kDown;
  }
  if (deadline.expired(millis()) || buttonPressed || !isfinite(bno.getOrientationY()) ||
      !motors.health().hasFeedback()) {
    return abortRamp();
  }
  const double traveledTicks = motors.averageTicks();
  uint8_t exitDistanceCm = 0;
  if (rampState == RampState::kUp && traveledTicks > kTicksPerTile) {
    exitDistanceCm = kTileLength / Motion::kRampUpExitDistanceDivisor;
  } else if (rampState == RampState::kDown &&
             traveledTicks > Motion::kRampDownExitTileFraction * kTicksPerTile) {
    exitDistanceCm = kTileLength / Motion::kRampDownExitDistanceDivisor;
  }

  if (exitDistanceCm != 0) {
    if (!moveDistance(exitDistanceCm, true, &deadline))
      return abortRamp();
    const float exitHeading = targetAngle;
    bool aligned = rotate(exitHeading, TurnFeedback::kAutomatic, &deadline);
    if (!aligned && !buttonPressed && !deadline.expired(millis()) &&
        motors.health().hasFeedback()) {
      if (Debug::kDebugMotion)
        Serial.println("Retrying ramp exit alignment.");
      const uint32_t remainingMs = deadline.remainingMs(millis());
      waitMs(remainingMs < Motion::kRampAlignmentRetryDelayMs ? remainingMs
                                                              : Motion::kRampAlignmentRetryDelayMs);
      if (!buttonPressed && !deadline.expired(millis()))
        aligned = rotate(exitHeading, TurnFeedback::kAutomatic, &deadline);
    }
    if (!aligned) {
      Serial.println("Ramp exit alignment incomplete.");
      return abortRamp();
    }
  }

  if (deadline.expired(millis()))
    return abortRamp();
  if (exitDistanceCm == 0)
    rampState = RampState::kNone;
  resetTicks();
  stop();
  if (!rampRealignmentPending_) {
    const uint32_t remainingMs = deadline.remainingMs(millis());
    waitMs(remainingMs < Motion::kRampExitSettleMs ? remainingMs : Motion::kRampExitSettleMs);
  }
  return RampResult::kHandled;
}
