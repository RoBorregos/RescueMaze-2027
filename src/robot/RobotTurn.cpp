#include "robot/MotionDeadline.h"
#include "robot/Robot.h"

namespace {
float checkpointHeadingDegrees(float estimatedHeadingDegrees) {
    float headingDegrees = fmodf(estimatedHeadingDegrees, 360.0f);
    if (!isfinite(headingDegrees)) {
        return headingDegrees;
    }
    if (headingDegrees < 0.0f) {
        headingDegrees += 360.0f;
    }
    if (headingDegrees > 315.0f || headingDegrees <= 45.0f) {
        return 0.0f;
    }
    if (headingDegrees <= 135.0f) {
        return 90.0f;
    }
    if (headingDegrees <= 225.0f) {
        return 180.0f;
    }
    return 270.0f;
}
} // namespace

void Robot::holdHeading(float headingDegrees) {
  targetAngle = fmodf(headingDegrees, 360.0f);
  if (targetAngle < 0.0f) targetAngle += 360.0f;
}

bool Robot::rotate(float headingDegrees, TurnFeedback feedback) {
  return rotate(headingDegrees, feedback, nullptr);
}

bool Robot::rotate(float headingDegrees, TurnFeedback feedback, const MotionDeadline *deadline) {
  const float previousTarget = targetAngle;
  targetAngle = fmodf(headingDegrees, 360.0f);
  if (targetAngle < 0.0f) targetAngle += 360.0f;

  int anchorTicks[MotorID::kCount];
  chassis.readTicks(anchorTicks);
  float anchorHeading = estimatedHeading_;
  uint32_t anchorReportMs = 0;
  bool hasAnchorReport = false;
  uint32_t startedMs = millis();
  bool reachedTarget = false;
  bool timedOut = false;
  bool timeoutRetryUsed = false;
  float headingAtTimeoutCheck = estimatedHeading_;
  bool usingEncoders = feedback == TurnFeedback::kEncodersOnly;
  int turnDirection = 0;
  int halfTurnDirection = 0;
  constexpr float kHalfTurnLockReleaseDegrees = 90.0f;
  bool settling = false;
  uint32_t settleStartedMs = 0;
  uint32_t timeoutMs = Motion::kTurnTimeoutMs;
  // A slow turn may stall briefly while the PID raises PWM; that is not a reason to stop.
  chassis.consumeStall();
  while (!buttonPressed && (!deadline || !deadline->expired(millis())) && chassis.checkEncoderHealth()) {
    chassis.consumeStall();
    if (millis() - startedMs >= timeoutMs) {
      const float turnedDegrees = fabsf(remainderf(estimatedHeading_ - headingAtTimeoutCheck, 360.0f));
      if (timeoutRetryUsed || turnedDegrees < Motion::kTurnRetryMinProgressDegrees) {
        timedOut = true;
        break;
      }
      // Retry the remaining angle once if the turn was progressing.
      timeoutRetryUsed = true;
      headingAtTimeoutCheck = estimatedHeading_;
      startedMs = millis();
      Serial.println("Turn timed out; retrying the remaining angle.");
    }
    uint32_t reportMs;
    const bool hasHeading = !usingEncoders && bno.tryReadHeading(estimatedHeading_, &reportMs);
    if (hasHeading) {
      if (!hasAnchorReport || reportMs != anchorReportMs) {
        hasAnchorReport = true;
        anchorReportMs = reportMs;
        anchorHeading = estimatedHeading_;
        chassis.readTicks(anchorTicks);
      }
    } else {
      if (feedback == TurnFeedback::kBnoOnly) {
        Serial.println("Turn aborted: BNO heading unavailable.");
        break;
      }
      if (!chassis.health().hasFeedbackOnBothSides()) {
        Serial.println("Turn aborted: encoder feedback missing on one side.");
        break;
      }
      if (!usingEncoders && Debug::kDebugMotion) Serial.println("BNO unavailable; turning by encoders.");
      usingEncoders = true;
      estimatedHeading_ = anchorHeading + chassis.encoderTurnDegrees(anchorTicks);
    }
    float error = remainderf(targetAngle - estimatedHeading_, 360.0f);
    if (turnDirection == 0 && fabsf(error) >= Motion::kHalfTurnMinDegrees) {
      timeoutMs = Motion::kHalfTurnTimeoutMs;
      if (halfTurnDirection == 0) halfTurnDirection = error > 0.0f ? 1 : -1;
    }
    // Near 180 degrees noise can flip the sign of the error; keep the first direction until
    // the turn is clearly underway.
    if (halfTurnDirection != 0) {
      if (fabsf(error) < kHalfTurnLockReleaseDegrees) halfTurnDirection = 0;
      else error = halfTurnDirection * fabsf(error);
    }
    const float tolerance = usingEncoders ? Motion::kEncoderTurnToleranceDegrees :
                                           Motion::kTurnToleranceDegrees;
    const int direction = error > 0.0f ? 1 : -1;
    if (settling) {
      if (millis() - settleStartedMs < Motion::kTurnSettleMs) {
        waitMs(1);
        continue;
      }
      settling = false;
    }
    if (fabsf(error) <= tolerance || (turnDirection != 0 && direction != turnDirection)) {
      if (turnDirection == 0) {
        reachedTarget = true;
        break;
      }
      stop();
      turnDirection = 0;
      settling = true;
      settleStartedMs = millis();
      continue;
    }
    if (direction != turnDirection) {
      chassis.markTurnSpeedSamples();
      if (direction > 0) chassis.setRight();
      else chassis.setLeft();
      turnDirection = direction;
      chassis.inMotion = true;
    }
    const float speedCmS = constrain(Motion::kTurnSpeedGain * fabsf(error),
                                     Motion::kMinTurnSpeedCmS, Motion::kTurnSpeedCmS);
    chassis.pidAllWheels(Control::toWheelPidTicks(speedCmS));
  }
  stop();
  if (!reachedTarget) {
    targetAngle = previousTarget;
    if (timedOut) {
      Serial.println("Stopped: turn timed out.");
    }
  }
  if (reachedTarget) rampRealignmentPending_ = false;
  return reachedTarget;
}

bool Robot::left() {
  if (Debug::kDebugMotion) Serial.println("Turn requested: left.");
  return rotate(targetAngle - 90.0f);
}

bool Robot::right() {
  if (Debug::kDebugMotion) Serial.println("Turn requested: right.");
  return rotate(targetAngle + 90.0f);
}

void Robot::resetOrientation() {
    bno.resetOrientation();
    estimatedHeading_ = 0.0f;
    targetAngle = 0;
}

void Robot::alignAtCheckpoint() {
    bno.tryReadHeading(estimatedHeading_);
    const float targetHeadingDegrees = checkpointHeadingDegrees(estimatedHeading_);
    if (Debug::kDebugMotion) {
        Serial.printf("Checkpoint target heading: %.1f degrees.\n", targetHeadingDegrees);
    }

    constexpr float toleranceDegrees = Motion::kCheckpointAngleToleranceDegrees;
    const float currentHeadingDegrees = targetHeadingDegrees +
        remainderf(estimatedHeading_ - targetHeadingDegrees, 360.0f);
    const float errorDegrees = currentHeadingDegrees - targetHeadingDegrees;

    if (fabsf(errorDegrees) >= toleranceDegrees) {
        rotate(targetHeadingDegrees);
    }
}
