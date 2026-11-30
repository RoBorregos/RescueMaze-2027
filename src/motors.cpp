#include "motors.h"
#include "display.h"
#include "Pins_ID.h"

class motors::MotionDeadline {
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

namespace {
float advancePidTarget(float remainingCm, bool rampCaution) {
  const float maxSpeed = rampCaution ? MazeConfig::kTravelSpeedCmS / Motion::kRampCautionSpeedDivisor
                                     : MazeConfig::kTravelSpeedCmS;
  return Control::toWheelPidTicks(constrain(Motion::kDecelGain * remainingCm,
                                           Motion::kMinSpeedCmS, maxSpeed));
}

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
}

// Chassis setup and wheel control
motors::motors() {}

void motors::setupMotors() {
  for (uint8_t i = 0; i < 4; i++) {
    motor[i].initialize(Pins::digitalOne[i], Pins::digitalTwo[i],
                        Pins::pwmPin[i], i);
    myPID[i].changeConstants(kP_mov, kI_mov, kD_mov, movTime);
  }
  rampUpPID.changeConstants(kP_RampUp, kI_RampUp, kD_RampUp, rampTime);
  rampDownPID.changeConstants(kP_RampDown, kI_RampDown, kD_RampDown, rampTime);

  targetAngle = 0;
}

bool motors::checkEncoderHealth() {
  const uint32_t now = millis();
  for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel) {
    const bool signalLost = encoderHealth_.observe(
        wheel, motor[wheel].getTotalEncoderTics(), motor[wheel].getSpeed(), now);
    if (signalLost && Debug::kDebugMotion) {
      Serial.printf("Encoder signal lost on wheel %u.\n", unsigned(wheel));
    }
  }
  if (encoderHealth_.hasFeedback()) return true;
  if (inMotion) Serial.println("Stopped: no encoder feedback.");
  stop();
  return false;
}

void motors::PID_Wheel(float targetSpeed, int i) {
  if (!checkEncoderHealth()) return;
  const uint8_t partner = EncoderHealth::partner(i);
  if (encoderHealth_.failed(i)) {
    if (encoderHealth_.failed(partner)) {
      const float fraction = constrain(targetSpeed / kMaxSpeedForward, 0.0f, 1.0f);
      const int pwm = targetSpeed > 0.0f ?
          Motion::kNoEncoderMinPwm + fraction * (Motion::kNoEncoderMaxPwm - Motion::kNoEncoderMinPwm) : 0;
      motor[i].setSpeed(pwm);
    }
    return;
  }
  const float speed_setpoint = targetSpeed;
  int reference_pwm = motor[i].getSpeed();
  const float speedTics = fabsf(motor[i].getTicsSpeed());
  if (Debug::kDebugPid) {
    Serial.print("reference_pwm: ");
    Serial.println(reference_pwm);
    Serial.print("speedTics: ");
    Serial.println(speedTics);
  }
  float error = myPID[i].calculate_PID(speed_setpoint, speedTics);
  int speed = reference_pwm + error;
  const int maxPwm = encoderHealth_.hasFeedbackOnBothSides()
                         ? static_cast<int>(Control::kPwmMax)
                         : Motion::kNoEncoderMaxPwm;
  speed = constrain(speed, 0, maxPwm);
  motor[i].setSpeed(speed);
  if (encoderHealth_.failed(partner)) motor[partner].setSpeed(speed);
}

void motors::PID_AllWheels(float targetSpeed) {
  for (uint8_t i = 0; i < 4; i++) {
    PID_Wheel(targetSpeed, i);
    if (!encoderHealth_.hasFeedback()) break;
  }
}

bool motors::pidEncoders(float speedReference, bool forward) {
  if (!checkEncoderHealth()) return false;
  const bool singleSide = !encoderHealth_.hasFeedbackOnBothSides();
  const bool headingValid = bno.tryReadHeading(estimatedHeading_);
  static PID pidBno(Control::kHeadingKp, Control::kHeadingKi, Control::kHeadingKd,
                    Control::kHeadingPidPeriodMs);
  if (rampState != 0) changeAngle = 0;
  const float headingOffset = singleSide ? 0.0f : changeAngle;
  const float headingError = remainderf(targetAngle + headingOffset - estimatedHeading_, 360.0f);
  float correctionLimit = Control::kHeadingCorrectionMax;
  constexpr float singleSideSpeed = Control::toWheelPidTicks(Motion::kSingleSideSpeedCmS);
  if (singleSide) {
    if (!headingValid || !isfinite(headingError) ||
        fabsf(headingError) > Motion::kSingleSideMaxHeadingErrorDegrees) {
      stop();
      return false;
    }
    speedReference = constrain(speedReference, 0.0f, singleSideSpeed);
    correctionLimit = speedReference * Motion::kSingleSideCorrectionScale;
  }
  float correction = headingValid ? pidBno.calculate_PID(headingError, 0.0f) : 0.0f;
  correction = constrain(correction, -correctionLimit, correctionLimit);
  if (Debug::kDebugPid) Serial.println(correction);
  if (!forward) correction = -correction;
  float leftSpeed = speedReference + correction;
  float rightSpeed = speedReference - correction;
  if (singleSide) {
    const float faster = leftSpeed > rightSpeed ? leftSpeed : rightSpeed;
    if (faster > singleSideSpeed) {
      leftSpeed *= singleSideSpeed / faster;
      rightSpeed *= singleSideSpeed / faster;
    }
  }
  PID_Wheel(leftSpeed, MotorID::kFrontLeft);
  PID_Wheel(leftSpeed, MotorID::kBackLeft);
  PID_Wheel(rightSpeed, MotorID::kFrontRight);
  PID_Wheel(rightSpeed, MotorID::kBackRight);
  return encoderHealth_.hasFeedback();
}

void motors::setSpeed(uint16_t speed) {
  if (speed != 0 && !checkEncoderHealth()) return;
  for (uint8_t i = 0; i < 4; i++) {
    motor[i].setSpeed(speed);
  }
}

void motors::setahead() {
  for (int i = 0; i < 4; i++) {
    motor[i].ahead();
  }
  inMotion = true;
}

void motors::setback() {
  for (int i = 0; i < 4; i++) {
    motor[i].back();
  }
}

void motors::setright() {
  motor[MotorID::kBackLeft].ahead();
  motor[MotorID::kBackRight].back();
  motor[MotorID::kFrontLeft].ahead();
  motor[MotorID::kFrontRight].back();
}

void motors::setleft() {
  motor[MotorID::kBackLeft].back();
  motor[MotorID::kBackRight].ahead();
  motor[MotorID::kFrontLeft].back();
  motor[MotorID::kFrontRight].ahead();
}

void motors::setrightTraslation() {
  motor[MotorID::kBackLeft].stop();
  motor[MotorID::kBackRight].back();
  motor[MotorID::kFrontLeft].stop();
  motor[MotorID::kFrontRight].back();
}

void motors::setleftTraslation() {
  motor[MotorID::kBackLeft].back();
  motor[MotorID::kBackRight].stop();
  motor[MotorID::kFrontLeft].back();
  motor[MotorID::kFrontRight].stop();
}

void motors::stop() {
  for (uint8_t i = 0; i < 4; i++) {
    motor[i].stop();
  }
  setSpeed(0);
  encoderHealth_.endMotion();
  inMotion = false;
}

// Wheel feedback
void motors::resetTics() {
  for (uint8_t i = 0; i < 4; i++) {
    motor[i].resetTics();
  }
}

double motors::getAverageTicks() {
  checkEncoderHealth();
  int counts[MotorID::kCount];
  for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel)
    counts[wheel] = abs(motor[wheel].getTics());
  return encoderHealth_.average(counts);
}

double motors::getTicsSpeed() {
  checkEncoderHealth();
  float speeds[MotorID::kCount];
  for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel)
    speeds[wheel] = fabsf(motor[wheel].getTicsSpeed());
  return encoderHealth_.average(speeds);
}

float motors::getCurrentDistanceCm() {
  return getAverageTicks() * Geometry::kCmPerRisingTick;
}

void motors::printSpeeds() {
  float speedM1 = motor[0].getSpeed();
  float speedM2 = motor[1].getSpeed();
  float speedM3 = motor[2].getSpeed();
  float speedM4 = motor[3].getSpeed();
  Serial.println("speed:");
  Serial.print("Motor1:");
  Serial.print(speedM1);
  Serial.print("Motor2:");
  Serial.print(speedM2);
  Serial.print("Motor3:");
  Serial.print(speedM3);
  Serial.print("Motor4:");
  Serial.println(speedM4);
}

// Distance and tile movement
bool motors::moveDistance(uint8_t targetDistanceCm, bool forward) {
  return moveDistance(targetDistanceCm, forward, nullptr);
}

bool motors::moveDistance(uint8_t targetDistanceCm, bool forward,
                          const MotionDeadline *deadline) {
  if (deadline && deadline->expired(millis())) {
    stop();
    return false;
  }
  forward ? setahead() : setback();
  resetTics();
  const uint32_t startedMs = millis();
  const uint32_t timeoutMs = Motion::kDistanceMoveMarginMs +
      static_cast<uint32_t>(targetDistanceCm * 1000.0f / Motion::kMinSpeedCmS);
  bool reachedTarget = false;
  bool timedOut = false;
  while (!buttonPressed && (!deadline || !deadline->expired(millis())) &&
         checkEncoderHealth()) {
    if (getCurrentDistanceCm() >= targetDistanceCm) {
      reachedTarget = true;
      break;
    }
    if (millis() - startedMs >= timeoutMs) {
      timedOut = true;
      break;
    }
    if (!pidEncoders((kMinSpeedForward + kMaxSpeedForward) / 2, forward)) break;
  }
  stop();
  if (timedOut) Serial.println("Distance move timed out.");
  return reachedTarget;
}

void motors::back() { setback(); }

AdvanceResult motors::ahead() {
  blackTile = false;
  blueTile = false;
  checkpoint = false;
  // Double check before starting the tile.
  if (buttonPressed || !passObstacle() || !passObstacle()) return {};
  nearWall();
  resetTics();

  using Reference = TileAdvance::Reference;
  const auto readReference = [this](uint8_t slot, uint16_t maxMm, float &cm, uint32_t *sampleTimeMs = nullptr) {
    uint16_t mm = 0;
    if (!vlx[slot].readValidMillimeters(mm, sampleTimeMs) || mm < MazeConfig::kWallReferenceMinMm || mm >= maxMm) return false;
    cm = mm / 10.0f;
    return true;
  };

  constexpr uint16_t maxFrontMm = MazeConfig::kWallReferenceMaxMm;
  constexpr uint16_t maxInitialBackMm = maxFrontMm - Geometry::kTileSizeCm * 10;
  uint16_t frontLeftMm = 0, frontRightMm = 0;
  const bool frontLeftRead = vlx[vlxID::frontLeft].readValidMillimeters(frontLeftMm);
  const bool frontRightRead = vlx[vlxID::frontRight].readValidMillimeters(frontRightMm);
  const bool frontLeftValid = frontLeftRead && frontLeftMm >= MazeConfig::kWallReferenceMinMm && frontLeftMm < maxFrontMm;
  const bool frontRightValid = frontRightRead && frontRightMm >= MazeConfig::kWallReferenceMinMm && frontRightMm < maxFrontMm;
  const bool rampCaution = !frontLeftRead || !frontRightRead;
  float wallCm = 0.0f;
  Reference reference = Reference::kEncoder;
  uint8_t wallSlot = vlxID::backLeft;
  float wallTargetCm = 0.0f;
  float encoderTargetCm = kTileLength;

  const bool startsOnSlope = abs(bno.getOrientationY()) > Motion::kStartOnSlopeAngleDegrees;
  if (startsOnSlope) {
    // Preserve the original shortened encoder step when already on a slope.
    encoderTargetCm -= kTileLength / Motion::kSlopeAdvanceReductionDivisor;
  } else if (frontLeftValid || frontRightValid) {
    reference = Reference::kFront;
    const bool useLeft = frontLeftValid && (!frontRightValid || frontLeftMm >= frontRightMm);
    wallSlot = useLeft ? vlxID::frontLeft : vlxID::frontRight;
    wallCm = (useLeft ? frontLeftMm : frontRightMm) / 10.0f;
    wallTargetCm = findNearest(wallCm, targetDistances, 2, true);
  } else if (readReference(wallSlot, maxInitialBackMm, wallCm)) {
    reference = Reference::kBack;
    wallTargetCm = findNearest(wallCm, targetDistancesB, 2, false);
  }

  float lastWallEncoderCm = 0.0f;
  TileAdvance advance(reference, wallTargetCm, encoderTargetCm);
  FrontWallCandidate candidate;
  const uint32_t advanceStartedMs = millis();
  const MotionDeadline deadline(advanceStartedMs, Motion::kTileAdvanceTimeoutMs);
  uint32_t lastFrontProbeMs = advanceStartedMs;
  const float initialDistanceCm = getCurrentDistanceCm();
  float remaining = advance.remainingCm(initialDistanceCm, true, wallCm);
  AdvanceResult result;
  if (advance.done(remaining)) {
    stop();
    resetTics();
    result.status = AdvanceStatus::kNoAdvance;
    return result;
  }
  bool motionInterrupted = false;
  bool singleSide = false;
  Reference corroboratingWall = Reference::kEncoder;
  uint32_t lastCheckSampleMs = 0;
  uint8_t wallMismatches = 0;
  while (!advance.done(remaining) && checkEncoderHealth()) {
    if (deadline.expired(millis())) {
      result.status = AdvanceStatus::kTimedOut;
      break;
    }
    if (!singleSide && !encoderHealth_.hasFeedbackOnBothSides()) {
      singleSide = true;
      corroboratingWall = advance.reference();
      candidate.reset();
      advance.useEncoderReference();
    }
    setahead();
    result.blackTileRetreat = checkTileColor();
    if (blackTile || buttonPressed) break;
    if (detectRamp()) {
      const MotionDeadline rampDeadline(millis(), Motion::kRampTimeoutMs);
      const RampResult rampResult = ramp(rampDeadline);
      if (rampResult == RampResult::kTimedOut) result.status = AdvanceStatus::kTimedOut;
      motionInterrupted = rampResult != RampResult::kHandled;
      break;
    }
    if (!singleSide && slope && getCurrentDistanceCm() >= encoderTargetCm) {
      result.status = AdvanceStatus::kCompleted;
      break;
    }

    if (singleSide) {
      const float encoderCm = getCurrentDistanceCm();
      remaining = advance.remainingCm(encoderCm, true, wallCm);
      uint16_t leftMm = 0, rightMm = 0;
      uint32_t leftMs = 0, rightMs = 0;
      const bool haveLeft = vlx[vlxID::frontLeft].readValidMillimeters(leftMm, &leftMs);
      const bool haveRight = vlx[vlxID::frontRight].readValidMillimeters(rightMm, &rightMs);
      if ((haveLeft && leftMm <= MazeConfig::kFrontStopMm) ||
          (haveRight && rightMm <= MazeConfig::kFrontStopMm)) {
        motionInterrupted = true;
        break;
      }
      if (corroboratingWall != Reference::kEncoder) {
        float sampleCm = 0.0f;
        uint32_t sampleMs = 0;
        if (readReference(wallSlot, maxFrontMm, sampleCm, &sampleMs) &&
            sampleMs != lastCheckSampleMs) {
          lastCheckSampleMs = sampleMs;
          const float encoderTravelCm = encoderCm - lastWallEncoderCm;
          const float wallTravelCm = corroboratingWall == Reference::kFront
                                         ? wallCm - sampleCm : sampleCm - wallCm;
          if (fabsf(wallTravelCm - encoderTravelCm) > MazeConfig::kWallReferenceJumpMm / 10.0f)
            ++wallMismatches;
          else
            wallMismatches = 0;
        }
      } else {
        const bool leftUsable = haveLeft && leftMm < maxFrontMm;
        const bool rightUsable = haveRight && rightMm < maxFrontMm;
        if (leftUsable || rightUsable) {
          const bool useLeft = leftUsable && (!rightUsable || leftMm >= rightMm);
          const uint8_t slot = useLeft ? vlxID::frontLeft : vlxID::frontRight;
          const float sampleCm = (useLeft ? leftMm : rightMm) / 10.0f;
          const uint32_t sampleMs = useLeft ? leftMs : rightMs;
          if (candidate.observe(slot, sampleCm, encoderCm, sampleMs)) {
            corroboratingWall = Reference::kFront;
            wallSlot = slot;
            wallCm = sampleCm;
            lastWallEncoderCm = encoderCm;
            lastCheckSampleMs = sampleMs;
          }
        } else {
          candidate.reset();
        }
      }
      if (wallMismatches >= 2 || advance.done(remaining)) {
        motionInterrupted = wallMismatches != 0;
        break;
      }
      if (!pidEncoders(advancePidTarget(remaining, rampCaution), true)) {
        motionInterrupted = true;
        break;
      }
      continue;
    }

    if (!pidEncoders(advancePidTarget(remaining, rampCaution), true)) {
      motionInterrupted = true;
      break;
    }
    if (!encoderHealth_.hasFeedbackOnBothSides()) continue;

    // Keep the same sensor while it still sees the original wall.
    // Encoder counts have been accumulating since the start of this tile.
    bool validWall = true;
    if (advance.reference() != Reference::kEncoder) {
      const auto sampleWall = [&](float &sampleCm) {
        if (!readReference(wallSlot, maxFrontMm, sampleCm)) return false;
        // A sudden jump away from the expected range usually means another wall.
        const float traveled = getCurrentDistanceCm() - lastWallEncoderCm;
        const float expected = wallCm +
            (advance.reference() == Reference::kFront ? -traveled : traveled);
        return fabsf(sampleCm - expected) <= MazeConfig::kWallReferenceJumpMm / 10.0f;
      };
      float sampleCm = 0.0f;
      validWall = sampleWall(sampleCm);
      if (validWall) {
        wallCm = sampleCm;
        lastWallEncoderCm = getCurrentDistanceCm();
      } else if (Debug::kDebugWalls) {
        Serial.println("Wall reference lost; using encoders.");
      }
    }
    remaining = advance.remainingCm(getCurrentDistanceCm(), validWall, wallCm);
    const uint32_t now = millis();
    if (advance.canAdoptFront() && !advance.done(remaining) &&
        !startsOnSlope && !slope && now - lastFrontProbeMs >= MazeConfig::kFrontWallProbeMs) {
      lastFrontProbeMs = now;
      float leftCm = 0.0f, rightCm = 0.0f;
      uint32_t leftSampleMs = 0, rightSampleMs = 0;
      const bool haveLeft = readReference(vlxID::frontLeft, maxFrontMm, leftCm, &leftSampleMs);
      const bool haveRight = readReference(vlxID::frontRight, maxFrontMm, rightCm, &rightSampleMs);
      const float encoderCm = getCurrentDistanceCm();
      remaining = advance.remainingCm(encoderCm, true, wallCm);
      if (haveLeft || haveRight) {
        const bool pickLeft = haveLeft && (!haveRight || leftCm >= rightCm);
        const uint8_t candidateSlot = pickLeft ? vlxID::frontLeft : vlxID::frontRight;
        const float candidateCm = pickLeft ? leftCm : rightCm;
        const uint32_t sampleTimeMs = pickLeft ? leftSampleMs : rightSampleMs;
        if (!advance.done(remaining) &&
            candidate.observe(candidateSlot, candidateCm, encoderCm, sampleTimeMs) &&
            advance.adoptFront(encoderCm, candidateCm)) {
          wallSlot = candidateSlot;
          wallCm = candidateCm;
          lastWallEncoderCm = encoderCm;
          remaining = advance.remainingCm(encoderCm, true, wallCm);
          if (Debug::kDebugWalls) Serial.println("Front wall confirmed; centering on it.");
        }
      } else {
        candidate.reset();
      }
    }
  }
  slope = false;
  stop();
  if (result.status == AdvanceStatus::kTimedOut) {
    resetTics();
    Serial.println("Tile advance timed out.");
    return result;
  }
  if (result.status == AdvanceStatus::kInterrupted && !motionInterrupted &&
      !buttonPressed && encoderHealth_.hasFeedback()) {
    result.status = advance.completionStatus(remaining, getCurrentDistanceCm());
  }
  if (result.status != AdvanceStatus::kNoAdvance && !motionInterrupted &&
      !rampRealignmentPending_ && !blackTile && !buttonPressed && encoderHealth_.hasFeedback())
    result.blackTileRetreat = checkTileColor(true);
  if (blackTile) result.status = AdvanceStatus::kBlackTile;
  resetTics();
  return result;
}

float motors::findNearest(float number, const float numbers[], uint8_t size,
                            bool frontVlx) {
  if (frontVlx)
    number -= kTileLength;
  else if (!frontVlx)
    number += kTileLength;
  float nearest = numbers[0];
  float minDifference = abs(number - numbers[0]);
  for (uint8_t i = 1; i < size; i++) {
    float currentDifference = abs(number - numbers[i]);
    if (currentDifference < minDifference) {
      nearest = numbers[i];
      minDifference = currentDifference;
    }
  }
  return nearest;
}

float motors::nearWall() {
  constexpr uint16_t clearanceMm = MazeConfig::kLateralClearanceCm * 10;
  if (vlx[vlxID::leftFront].readWall(clearanceMm) == WallReading::kWall) {
    changeAngle = maxChangeAngle;
  } else if (vlx[vlxID::rightFront].readWall(clearanceMm) == WallReading::kWall) {
    changeAngle = -maxChangeAngle;
  } else {
    changeAngle = 0;
  }
  return changeAngle;
}

bool motors::passObstacle() {
  const float originalHeading = targetAngle;
  bno.tryReadHeading(estimatedHeading_);
  const bool needsAlignment = rampRealignmentPending_ ||
      fabsf(remainderf(originalHeading - estimatedHeading_, 360.0f)) >= Motion::kObstacleHeadingChangeDegrees;
  if (needsAlignment && !rotate(originalHeading)) return false;

  const WallReading left = vlx[vlxID::frontLeft].readWall(kObstacleDistanceMm);
  const WallReading right = vlx[vlxID::frontRight].readWall(kObstacleDistanceMm);
  // A detour needs a confirmed obstacle and a confirmed open side.
  if (left == WallReading::kUnknown || right == WallReading::kUnknown || left == right)
    return true;
  const bool leftBlocked = left == WallReading::kWall;

  if (!moveDistance(Motion::kObstacleRetreatCm, false)) return false;
  limitColition = true;
  const float sideHeading = originalHeading +
      (leftBlocked ? Motion::kObstacleTurnDegrees : -Motion::kObstacleTurnDegrees);
  const bool restored = rotate(sideHeading) &&
      moveDistance(Motion::kObstaclePassCm, true) && rotate(originalHeading);
  limitColition = false;
  targetAngle = originalHeading;
  return restored;
}

WallReading motors::readWall(uint8_t direction) {
  uint8_t relativeDir = 0;
  int deltaTargetAngle = static_cast<int>(targetAngle);
  switch (deltaTargetAngle) {
  case 0:
  case 360:
    relativeDir = 0;
    break;
  case 90:
    relativeDir = 1;
    break;
  case 180:
    relativeDir = 2;
    break;
  case 270:
    relativeDir = 3;
    break;
  default:
    // Unexpected orientation, keep default (front)
    relativeDir = 0;
    break;
  }
  constexpr uint8_t slotsBySide[][2] = {
      {vlxID::frontLeft, vlxID::frontRight},
      {vlxID::rightFront, vlxID::rightBack},
      {vlxID::backLeft, vlxID::backRight},
      {vlxID::leftFront, vlxID::leftBack},
  };
  if (direction >= 4) return WallReading::kUnknown;
  const uint8_t robotSide = rulet[relativeDir][direction];
  const auto &slots = slotsBySide[robotSide];
  const uint16_t wallDistance = robotSide == 0 ? MazeConfig::kFrontWallDistanceMm :
                                robotSide == 2 ? MazeConfig::kBackWallDistanceMm :
                                                 MazeConfig::kSideWallDistanceMm;
  const bool firstInstalled = vlx[slots[0]].initialized;
  const bool secondInstalled = vlx[slots[1]].initialized;

  const WallReading first = firstInstalled ? vlx[slots[0]].readWall(wallDistance)
                                             : WallReading::kUnknown;
  const WallReading second = secondInstalled ? vlx[slots[1]].readWall(wallDistance)
                                             : WallReading::kUnknown;
  WallReading result = firstInstalled ? first : second;
  if (firstInstalled && secondInstalled && first != second) {
    result = WallReading::kUnknown;
  }
  if (Debug::kDebugWalls) {
    constexpr const char *sideNames[] = {"front", "right", "back", "left"};
    const char *status = result == WallReading::kWall ? "wall" :
                         result == WallReading::kOpen ? "open" : "unknown";
    Serial.printf("Wall check (%s): %s.\n", sideNames[robotSide], status);
  }
  return result;
}

// Heading and turns
float motors::encoderTurnDegrees(const int *startTicks) {
  int ticks[MotorID::kCount];
  for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel)
    ticks[wheel] = motor[wheel].getTics() - startTicks[wheel];
  const float difference = encoderHealth_.leftAverage(ticks) - encoderHealth_.rightAverage(ticks);
  const float degrees = difference * Geometry::kCmPerRisingTick * 180.0f /
      (Geometry::kPi * Geometry::kTrackWidthCm);
  return Motion::scaleEncoderTurn(degrees);
}

bool motors::rotateByEncoders(float degrees) {
  return rotate(estimatedHeading_ + degrees, TurnFeedback::kEncodersOnly);
}

bool motors::rotate(float headingDegrees, TurnFeedback feedback) {
  return rotate(headingDegrees, feedback, nullptr);
}

bool motors::rotate(float headingDegrees, TurnFeedback feedback, const MotionDeadline *deadline) {
  const float previousTarget = targetAngle;
  targetAngle = fmodf(headingDegrees, 360.0f);
  if (targetAngle < 0.0f) targetAngle += 360.0f;

  int anchorTicks[MotorID::kCount];
  for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel)
    anchorTicks[wheel] = motor[wheel].getTics();
  float anchorHeading = estimatedHeading_;
  uint32_t anchorReportMs = 0;
  bool hasAnchorReport = false;
  const uint32_t startedMs = millis();
  bool reachedTarget = false;
  bool usingEncoders = feedback == TurnFeedback::kEncodersOnly;
  int turnDirection = 0;
  uint32_t timeoutMs = Motion::kTurnTimeoutMs;
  while (!buttonPressed && millis() - startedMs < timeoutMs &&
         (!deadline || !deadline->expired(millis())) && checkEncoderHealth()) {
    uint32_t reportMs;
    const bool hasHeading = !usingEncoders && bno.tryReadHeading(estimatedHeading_, &reportMs);
    if (hasHeading) {
      if (!hasAnchorReport || reportMs != anchorReportMs) {
        hasAnchorReport = true;
        anchorReportMs = reportMs;
        anchorHeading = estimatedHeading_;
        for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel)
          anchorTicks[wheel] = motor[wheel].getTics();
      }
    } else {
      if (feedback == TurnFeedback::kBnoOnly) {
        Serial.println("Turn aborted: BNO heading unavailable.");
        break;
      }
      if (!encoderHealth_.hasFeedbackOnBothSides()) {
        Serial.println("Turn aborted: encoder feedback missing on one side.");
        break;
      }
      if (!usingEncoders && Debug::kDebugMotion) Serial.println("BNO unavailable; turning by encoders.");
      usingEncoders = true;
      estimatedHeading_ = anchorHeading + encoderTurnDegrees(anchorTicks);
    }
    const float error = remainderf(targetAngle - estimatedHeading_, 360.0f);
    if (turnDirection == 0 && fabsf(error) >= Motion::kHalfTurnMinDegrees)
      timeoutMs = Motion::kHalfTurnTimeoutMs;
    const float tolerance = usingEncoders ? Motion::kEncoderTurnToleranceDegrees :
                                           Motion::kTurnToleranceDegrees;
    if (fabsf(error) <= tolerance) {
      reachedTarget = true;
      break;
    }
    const int direction = error > 0.0f ? 1 : -1;
    if (direction != turnDirection) {
      if (turnDirection != 0) stop();
      if (direction > 0) setright();
      else setleft();
      turnDirection = direction;
      inMotion = true;
    }
    const float speedCmS = constrain(Motion::kTurnSpeedGain * fabsf(error),
                                     Motion::kMinTurnSpeedCmS, Motion::kTurnSpeedCmS);
    PID_AllWheels(Control::toWheelPidTicks(speedCmS));
  }
  stop();
  if (!reachedTarget) {
    targetAngle = previousTarget;
    if (millis() - startedMs >= timeoutMs) {
      Serial.println("Stopped: turn timed out.");
    }
  }
  if (reachedTarget) rampRealignmentPending_ = false;
  return reachedTarget;
}

bool motors::left() {
  if (Debug::kDebugMotion) Serial.println("Turn requested: left.");
  return rotate(targetAngle - 90.0f);
}

bool motors::right() {
  if (Debug::kDebugMotion) Serial.println("Turn requested: right.");
  return rotate(targetAngle + 90.0f);
}

void motors::resetOrientation() {
    bno.resetOrientation();
    estimatedHeading_ = 0.0f;
    targetAngle = 0;
}

// Ramp movement
bool motors::rampInFront() {
  uint16_t leftMm, rightMm;
  return vlx[vlxID::frontLeft].readValidMillimeters(leftMm) &&
         vlx[vlxID::frontRight].readValidMillimeters(rightMm) &&
         (static_cast<int>(leftMm) - rightMm) / 10.0f >= MazeConfig::kRampFrontDifferenceCm;
}

bool motors::detectRamp() {
  const float pitchDegrees = bno.getOrientationY();
  if (fabsf(pitchDegrees) > Motion::kSlopeAngleDegrees) slope = true;
  return fabsf(pitchDegrees) >= kMinRampOrientation;
}

motors::RampResult motors::ramp(const MotionDeadline &deadline) {
  const auto abortRamp = [this, &deadline]() {
    stop();
    resetTics();
    rampState = rampID::kNone;
    limitColition = false;
    rampRealignmentPending_ = true;
    return deadline.expired(millis()) ? RampResult::kTimedOut : RampResult::kInterrupted;
  };
  if (deadline.expired(millis())) return abortRamp();
  resetTics();
  setahead();
  while (!deadline.expired(millis()) &&
         bno.getOrientationY() > Motion::kSlopeAngleDegrees && checkEncoderHealth()) {
    if (deadline.expired(millis()) || buttonPressed || limitColition) return abortRamp();
    float error;
    vlx[vlxID::rightFront].getDistance();
    vlx[vlxID::leftFront].getDistance();
    if (encoderHealth_.hasFeedbackOnBothSides() &&
        (vlx[vlxID::rightFront].distance < MazeConfig::kRampWallDistanceCm &&
         vlx[vlxID::leftFront].distance < MazeConfig::kRampWallDistanceCm) &&
        (vlx[vlxID::rightFront].distance < MazeConfig::kLateralClearanceCm || vlx[vlxID::leftFront].distance < MazeConfig::kLateralClearanceCm)) {
      error = rampUpPID.calculate_PID(
          0, (vlx[vlxID::rightFront].distance - vlx[vlxID::leftFront].distance));
      error = constrain(error, -Control::kRampUpCorrectionMax, Control::kRampUpCorrectionMax);
      PID_Wheel(kSpeedRampUp - error, MotorID::kFrontLeft);
      PID_Wheel(kSpeedRampUp - error, MotorID::kBackLeft);
      PID_Wheel(kSpeedRampUp + error, MotorID::kFrontRight);
      PID_Wheel(kSpeedRampUp + error, MotorID::kBackRight);
    } else {
      if (!pidEncoders(kSpeedRampUp, true)) return abortRamp();
    }
    const bool enteringRampUp = rampState != rampID::kUp;
    rampState = rampID::kUp;
    if (Debug::kDebugMotion && enteringRampUp) Display::print("Ramp up");
  }
  while (!deadline.expired(millis()) &&
         bno.getOrientationY() < -Motion::kSlopeAngleDegrees && checkEncoderHealth()) {
    if (deadline.expired(millis()) || buttonPressed || limitColition) return abortRamp();
    float error;
    vlx[vlxID::rightFront].getDistance();
    vlx[vlxID::leftFront].getDistance();
    if (encoderHealth_.hasFeedbackOnBothSides() &&
        (vlx[vlxID::rightFront].distance < MazeConfig::kRampWallDistanceCm &&
         vlx[vlxID::leftFront].distance < MazeConfig::kRampWallDistanceCm) &&
        (vlx[vlxID::rightFront].distance < MazeConfig::kLateralClearanceCm || vlx[vlxID::leftFront].distance < MazeConfig::kLateralClearanceCm)) {
      error = rampDownPID.calculate_PID(
          0, (vlx[vlxID::rightFront].distance - vlx[vlxID::leftFront].distance));
      error = constrain(error, -Control::kRampDownCorrectionMax, Control::kRampDownCorrectionMax);
      PID_Wheel(kSpeedRampDown - error, MotorID::kFrontLeft);
      PID_Wheel(kSpeedRampDown - error, MotorID::kBackLeft);
      PID_Wheel(kSpeedRampDown + error, MotorID::kFrontRight);
      PID_Wheel(kSpeedRampDown + error, MotorID::kBackRight);
    } else {
      if (!pidEncoders(kSpeedRampDown, true)) return abortRamp();
    }
    rampState = rampID::kDown;
  }
  if (deadline.expired(millis()) || buttonPressed || limitColition ||
      !isfinite(bno.getOrientationY()) || !encoderHealth_.hasFeedback()) {
    return abortRamp();
  }
  const double traveledTicks = getAverageTicks();
  uint8_t exitDistanceCm = 0;
  if (rampState == rampID::kUp && traveledTicks > kTicsPerTile) {
    exitDistanceCm = kTileLength / Motion::kRampUpExitDistanceDivisor;
  } else if (rampState == rampID::kDown && traveledTicks > Motion::kRampDownExitTileFraction * kTicsPerTile) {
    exitDistanceCm = kTileLength / Motion::kRampDownExitDistanceDivisor;
  }

  if (exitDistanceCm != 0) {
    if (!moveDistance(exitDistanceCm, true, &deadline)) return abortRamp();
    const float exitHeading = targetAngle;
    bool aligned = rotate(exitHeading, TurnFeedback::kAutomatic, &deadline);
    if (!aligned && !buttonPressed && !deadline.expired(millis()) && encoderHealth_.hasFeedback()) {
      if (Debug::kDebugMotion) Serial.println("Retrying ramp exit alignment.");
      const uint32_t remainingMs = deadline.remainingMs(millis());
      wait(remainingMs < Motion::kRampAlignmentRetryDelayMs ? remainingMs : Motion::kRampAlignmentRetryDelayMs);
      if (!buttonPressed && !deadline.expired(millis()))
        aligned = rotate(exitHeading, TurnFeedback::kAutomatic, &deadline);
    }
    if (!aligned) {
      Serial.println("Ramp exit alignment incomplete.");
      return abortRamp();
    }
  }

  if (deadline.expired(millis())) return abortRamp();
  if (exitDistanceCm == 0) rampState = rampID::kNone;
  limitColition = false;
  resetTics();
  stop();
  if (!rampRealignmentPending_) {
    const uint32_t remainingMs = deadline.remainingMs(millis());
    wait(remainingMs < Motion::kRampExitSettleMs ? remainingMs : Motion::kRampExitSettleMs);
  }
  return RampResult::kHandled;
}

// Floor events and checkpoint alignment
BlackTileRetreatResult motors::checkTileColor(bool atEnd) {
  if (!MazeConfig::kUseFloorColor || !tcs_.isReady() || buttonPressed) return {};
  const uint32_t now = millis();
  if (!atEnd && now - lastFloorColorSampleMs_ < MazeConfig::kFloorColorSampleMs) return {};
  lastFloorColorSampleMs_ = now;
  const FloorTile tile = tcs_.readTile();
  if (tile == FloorTile::kBlack) {
    stop();
    blackTile = true;
    if (Debug::kDebugFloorColor) Serial.println("Black tile detected.");
    BlackTileRetreatResult retreat;
    retreat.status = BlackTileRetreatStatus::kIncomplete;
    retreat.advancedCm = getCurrentDistanceCm();
    const float minimumReturnCm = retreat.advancedCm - MazeConfig::kBlackTileReturnToleranceCm;
    resetTics();
    const uint32_t retreatStartedMs = millis();
    while (retreat.advancedCm > 0.0f &&
           (retreat.retreatedCm == 0.0f || retreat.retreatedCm < minimumReturnCm) &&
           !buttonPressed &&
           millis() - retreatStartedMs < MazeConfig::kBlackTileRetreatTimeoutMs &&
           checkEncoderHealth() && encoderHealth_.hasFeedbackOnBothSides()) {
      setback();
      const float remainingCm = retreat.advancedCm - retreat.retreatedCm;
      if (!pidEncoders(advancePidTarget(remainingCm, false), false)) break;
      retreat.retreatedCm = getCurrentDistanceCm();
    }
    stop();
    retreat.retreatedCm = getCurrentDistanceCm();
    if (!buttonPressed && encoderHealth_.hasFeedbackOnBothSides() &&
        retreat.retreatedCm > 0.0f && retreat.retreatedCm >= minimumReturnCm) {
      retreat.status = BlackTileRetreatStatus::kReturned;
    } else {
      Serial.println("Black tile retreat incomplete.");
    }
    resetTics();
    return retreat;
  } else if (tile == FloorTile::kBlue && atEnd) {
    if (Debug::kDebugFloorColor) Serial.println("Blue tile detected.");
    blueTile = true;
    wait(MazeConfig::kBlueTileWaitMs);
  } else if (tile == FloorTile::kCheckpoint && atEnd) {
    checkpoint = true;
    if (Debug::kDebugFloorColor) Serial.println("Checkpoint tile detected.");
  }
  return {};
}

void motors::alignAtCheckpoint() {
    bno.tryReadHeading(estimatedHeading_);
    const float targetHeadingDegrees = checkpointHeadingDegrees(estimatedHeading_);
    if (Debug::kDebugMotion) {
        Serial.printf("Checkpoint target heading: %.1f degrees.\n", targetHeadingDegrees);
    }

    constexpr float toleranceDegrees = Motion::kCheckpointAngleToleranceDegrees;
    const float currentHeadingDegrees = targetHeadingDegrees +
        remainderf(estimatedHeading_ - targetHeadingDegrees, 360.0f);
    const float errorDegrees = currentHeadingDegrees - targetHeadingDegrees;

    if (fabsf(errorDegrees) < toleranceDegrees || !rotate(targetHeadingDegrees)) {
        return;
    }
    if (errorDegrees < -toleranceDegrees) {
        if (ahead().status == AdvanceStatus::kCompleted && left()) ahead();
    } else if (errorDegrees > toleranceDegrees) {
        if (ahead().status == AdvanceStatus::kCompleted && right()) ahead();
    }
}

void motors::wait(unsigned long targetTime) {
  unsigned long initialTime = millis();
  while ((millis() - initialTime) < targetTime) {
    if (buttonPressed)
      break;
  }
}
