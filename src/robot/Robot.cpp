#include "robot/Robot.h"
#include "util/Timing.h"

Robot::Robot() {}

void Robot::setupMotors() {
  motors.setup();
  rampUpPID.changeConstants(Control::kRampUpKp, Control::kRampUpKi, Control::kRampUpKd,
                            Control::kRampPidPeriodMs);
  rampDownPID.changeConstants(Control::kRampDownKp, Control::kRampDownKi, Control::kRampDownKd,
                              Control::kRampPidPeriodMs);

  targetAngle = 0;
}

void Robot::stop() { motors.stop(); }

void Robot::resetTicks() {
  motors.resetTicks();
  headingAnchorSet_ = false; // The encoder heading anchor refers to the old counts.
}

bool Robot::driveStraight(float speedReference, bool forward) {
  if (!motors.checkEncoderHealth())
    return false;
  const bool singleSide = !motors.health().hasFeedbackOnBothSides();
  uint32_t reportMs = 0;
  float bnoHeading = 0.0f;
  const bool bnoValid = bno.tryReadHeading(bnoHeading, &reportMs) && isfinite(bnoHeading) &&
                        millis() - reportMs <= BnoConfig::kAdvanceReportFreshnessMs;
  bool headingValid = bnoValid;
  if (bnoValid) {
    estimatedHeading_ = bnoHeading;
    // Anchor the encoder estimate here in case the BNO drops out later.
    headingAnchorDegrees_ = bnoHeading;
    motors.readTicks(headingAnchorTicks_);
    headingAnchorSet_ = true;
  } else if (!singleSide) {
    // Without the BNO, estimate the heading from the wheel travel difference. With no earlier
    // BNO reading in this move, assume the robot starts aligned with the target.
    if (!headingAnchorSet_) {
      headingAnchorDegrees_ = targetAngle;
      motors.readTicks(headingAnchorTicks_);
      headingAnchorSet_ = true;
    }
    estimatedHeading_ = headingAnchorDegrees_ + motors.encoderTurnDegrees(headingAnchorTicks_);
    headingValid = true;
    if (!headingFallbackReported_) {
      headingFallbackReported_ = true;
      Serial.println("BNO heading unavailable; estimating the heading by encoders.");
    }
  }
  const float headingError =
      headingValid ? remainderf(targetAngle + headingBiasDegrees_ - estimatedHeading_, 360.0f)
                   : 0.0f;
  if (fabsf(headingError) > Motion::kMaxAdvanceHeadingErrorDegrees) {
    Serial.printf("Advance interrupted: heading error %.1f degrees.\n", headingError);
    stop();
    return false;
  }
  constexpr float singleSideSpeed = Control::toWheelPidTicks(Motion::kSingleSideSpeedCmS);
  if (singleSide) {
    if (!bnoValid || fabsf(headingError) > Motion::kSingleSideMaxHeadingErrorDegrees) {
      stop();
      return false;
    }
    speedReference = constrain(speedReference, 0.0f, singleSideSpeed);
  }
  constexpr float minSpeed = Control::toWheelPidTicks(Motion::kMinSpeedCmS);
  const float guidedSpeed =
      max(min(minSpeed, speedReference),
          speedReference / (1.0f + Control::kHeadingSlowdownPerDegree * fabsf(headingError)));
  const float correctionLimit = guidedSpeed * (singleSide ? Motion::kSingleSideCorrectionScale
                                                          : Control::kHeadingMaxCorrectionFraction);
  float correction =
      constrain(Control::toWheelPidTicks(Control::kHeadingCorrectionCmSPerDegree * headingError),
                -correctionLimit, correctionLimit);
  if (!forward)
    correction = -correction;
  const float peakSpeed = guidedSpeed + fabsf(correction);
  const float maxSpeed = singleSide ? singleSideSpeed : Motors::kMaxSpeedForward;
  const float scale = peakSpeed > maxSpeed ? maxSpeed / peakSpeed : 1.0f;
  const float leftSpeed = (guidedSpeed + correction) * scale;
  const float rightSpeed = (guidedSpeed - correction) * scale;
  if (Debug::kDebugPid) {
    Serial.printf("Heading PID: error=%.1f deg, side difference=%.1f ticks.\n", headingError,
                  correction * scale);
  }
  motors.pidWheel(leftSpeed, MotorID::kFrontLeft);
  motors.pidWheel(leftSpeed, MotorID::kBackLeft);
  motors.pidWheel(rightSpeed, MotorID::kFrontRight);
  motors.pidWheel(rightSpeed, MotorID::kBackRight);
  return motors.health().hasFeedback();
}

bool Robot::waitMs(uint32_t durationMs) {
  return Timing::waitMs(durationMs, [this] { return buttonPressed; });
}

Robot robot;
