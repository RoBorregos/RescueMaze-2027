#include "robot/MotionDeadline.h"
#include "robot/WallGeometry.h"
#include "robot/Robot.h"

namespace {
using namespace WallGeometry;

AdvanceRange readAdvanceRange(VLX &sensor) {
  AdvanceRange reading;
  reading.valid = sensor.readValidMillimeters(reading.millimeters, &reading.sampleMs);
  return reading;
}
} // namespace

// Distance and tile movement
bool Robot::moveDistance(uint8_t targetDistanceCm, bool forward) {
  return moveDistance(targetDistanceCm, forward, nullptr);
}

bool Robot::moveDistance(uint8_t targetDistanceCm, bool forward, const MotionDeadline *deadline) {
  if (deadline && deadline->expired(millis())) {
    stop();
    return false;
  }
  forward ? motors.setAhead() : motors.setBack();
  resetTicks();
  const uint32_t startedMs = millis();
  const uint32_t timeoutMs =
      Motion::kDistanceMoveMarginMs +
      static_cast<uint32_t>(targetDistanceCm * 1000.0f / Motion::kMinSpeedCmS);
  bool reachedTarget = false;
  bool timedOut = false;
  while (!buttonPressed && (!deadline || !deadline->expired(millis())) &&
         motors.checkEncoderHealth()) {
    if (motors.distanceCm() >= targetDistanceCm) {
      reachedTarget = true;
      break;
    }
    if (millis() - startedMs >= timeoutMs) {
      timedOut = true;
      break;
    }
    if (!driveStraight((Motors::kMinSpeedForward + Motors::kMaxSpeedForward) / 2, forward))
      break;
  }
  stop();
  if (timedOut)
    Serial.println("Short move timed out.");
  return reachedTarget;
}

AdvanceResult Robot::advanceTile() {
  rampState = RampState::kNone;
  headingFallbackReported_ = false;
  blackTile = false;
  blueTile = false;
  checkpoint = false;
  if (buttonPressed || (rampRealignmentPending_ && !rotate(targetAngle)))
    return {};
  resetTicks();

  using Reference = TileAdvance::Reference;
  const AdvanceRange initialLeft = readAdvanceRange(vlx[vlxID::frontLeft]);
  const AdvanceRange initialRight = readAdvanceRange(vlx[vlxID::frontRight]);
  if (initialLeft.isTooClose() || initialRight.isTooClose()) {
    stop();
    Serial.println("Tile not started: close obstacle at the front.");
    return {AdvanceStatus::kNoAdvance, {}};
  }
  float wallCm = 0.0f;
  Reference reference = Reference::kEncoder;
  uint8_t wallSlot = vlxID::backLeft;
  float wallTargetCm = 0.0f;
  float encoderTargetCm = kTileLength;
  uint32_t lastWallReadingMs = 0;

  const bool startsOnSlope = abs(bno.getOrientationY()) > Motion::kStartOnSlopeAngleDegrees;
  if (startsOnSlope) {
    // Starting on a slope, the encoder step is shorter.
    encoderTargetCm -= kTileLength / Motion::kSlopeAdvanceReductionDivisor;
  } else if (bool useLeft = false;
             MazeConfig::kAdvanceByWalls &&
             selectFrontReference(initialLeft, vlx[vlxID::frontLeft].initialized, initialRight,
                                  vlx[vlxID::frontRight].initialized, useLeft)) {
    reference = Reference::kFront;
    const AdvanceRange &front = useLeft ? initialLeft : initialRight;
    wallSlot = useLeft ? vlxID::frontLeft : vlxID::frontRight;
    wallCm = front.centimeters();
    lastWallReadingMs = front.sampleMs;
    wallTargetCm = max(MazeConfig::kCenterFrontMm / 10.0f, wallCm - encoderTargetCm);
  } else {
    const AdvanceRange rear =
        MazeConfig::kAdvanceByWalls ? readAdvanceRange(vlx[wallSlot]) : AdvanceRange{};
    if (rear.isReference()) {
      reference = Reference::kBack;
      wallCm = rear.centimeters();
      lastWallReadingMs = rear.sampleMs;
      wallTargetCm = wallCm + encoderTargetCm;
    }
  }

  TileAdvance advance(reference, wallTargetCm, encoderTargetCm);
  const uint32_t advanceStartedMs = millis();
  // The wall must show progress within the loss window counted from the start, not from the
  // older sample used to choose it.
  if (reference != Reference::kEncoder)
    lastWallReadingMs = advanceStartedMs;
  MotionDeadline deadline(advanceStartedMs, Motion::kTileAdvanceTimeoutMs);
  bool timeoutRetryUsed = false;
  float travelAtTimeoutCheckCm = 0.0f;
  bool stallRetryUsed = false;
  motors.consumeStall();
  float wallAvoidDegrees = 0.0f;
  bool sideReadingsReported = false;
  headingBiasDegrees_ = 0.0f;
  uint32_t lastRangePollMs = advanceStartedMs;
  uint32_t lastControlMs = advanceStartedMs - Control::kAdvanceControlPeriodMs;
  const float initialDistanceCm = motors.distanceCm();
  float remaining = advance.remainingCm(initialDistanceCm, true, wallCm);
  AdvanceResult result;
  if (advance.done(remaining)) {
    stop();
    Serial.printf("Tile not started: wall target already reached (remaining=%.1f cm).\n",
                  remaining);
    resetTicks();
    result.status = AdvanceStatus::kNoAdvance;
    return result;
  }
  bool motionInterrupted = false;
  bool rampTimedOut = false;
  motors.setAhead();
  while (!buttonPressed && motors.checkEncoderHealth()) {
    if (motors.consumeStall()) {
      if (stallRetryUsed) {
        motionInterrupted = true;
        Serial.println("Advance interrupted: wheels stalled again.");
        break;
      }
      // Brake, pause and retry once from here.
      stallRetryUsed = true;
      Serial.println("Wheels stalled; pausing and retrying the advance.");
      stop();
      waitMs(Motion::kStallRetryPauseMs);
      motors.setAhead();
      continue;
    }
    const uint32_t now = millis();
    if (deadline.expired(now)) {
      const float travelCm = motors.distanceCm();
      if (timeoutRetryUsed ||
          travelCm - travelAtTimeoutCheckCm < Motion::kAdvanceRetryMinProgressCm) {
        result.status = AdvanceStatus::kTimedOut;
        break;
      }
      // Retry the remaining distance once if the robot was still progressing.
      timeoutRetryUsed = true;
      travelAtTimeoutCheckCm = travelCm;
      deadline = MotionDeadline(now, Motion::kTileAdvanceTimeoutMs);
      Serial.println("Tile advance timed out; retrying the remaining distance.");
    }
    if (advance.reference() == Reference::kEncoder) {
      remaining = advance.remainingCm(motors.distanceCm(), false, wallCm);
      if (advance.done(remaining))
        break;
    }

    const bool controlDue = now - lastControlMs >= Control::kAdvanceControlPeriodMs;
    if (controlDue) {
      lastControlMs = now;
      result.blackTileRetreat = handleFloorColor();
      if (blackTile || buttonPressed)
        break;
      if (detectRamp()) {
        headingBiasDegrees_ = 0.0f; // The ramp centers itself with its own side PID.
        const MotionDeadline rampDeadline(millis(), Motion::kRampTimeoutMs);
        const RampResult rampResult = ramp(rampDeadline);
        if (rampResult == RampResult::kTimedOut) {
          result.status = AdvanceStatus::kTimedOut;
          rampTimedOut = true;
        } else if (rampResult == RampResult::kHandled && rampState != RampState::kNone) {
          result.status = AdvanceStatus::kRampCompleted;
        }
        motionInterrupted = rampResult != RampResult::kHandled;
        break;
      }
      if (motors.health().hasFeedbackOnBothSides() && slope &&
          motors.distanceCm() >= encoderTargetCm) {
        result.status = AdvanceStatus::kCompleted;
        break;
      }
    }

    if (now - lastRangePollMs >= MazeConfig::kAdvanceRangePollMs) {
      lastRangePollMs = now;
      const AdvanceRange left = readAdvanceRange(vlx[vlxID::frontLeft]);
      const AdvanceRange right = readAdvanceRange(vlx[vlxID::frontRight]);
      if (left.isTooClose() || right.isTooClose()) {
        motionInterrupted = true;
        Serial.println("Advance interrupted: close obstacle at the front.");
        break;
      }

      // Advancing by encoders, but a front wall still stops the robot at the tile-center distance.
      bool frontUseLeft = false;
      if (!MazeConfig::kAdvanceByWalls && advance.reference() == Reference::kEncoder &&
          selectFrontReference(left, vlx[vlxID::frontLeft].initialized, right,
                               vlx[vlxID::frontRight].initialized, frontUseLeft)) {
        const AdvanceRange &front = frontUseLeft ? left : right;
        if (front.millimeters <= MazeConfig::kCenterFrontMm + MazeConfig::kCenterToleranceMm) {
          wallSlot = frontUseLeft ? vlxID::frontLeft : vlxID::frontRight;
          wallCm = front.centimeters();
          lastWallReadingMs = now;
          advance.useFrontReference(MazeConfig::kCenterFrontMm / 10.0f);
          if (Debug::kDebugMotion) {
            Serial.printf("Front wall at the tile-center distance (%u mm); stopping.\n",
                          unsigned(front.millimeters));
          }
        }
      }

      const AdvanceRange leftSide = readAdvanceRange(vlx[vlxID::leftFront]);
      const AdvanceRange rightSide = readAdvanceRange(vlx[vlxID::rightFront]);
      const float sideAvoidDegrees = wallAvoidHeadingDegrees(leftSide, rightSide);
      if (Debug::kDebugMotion && !sideReadingsReported) {
        // Once per advance: what the side sensors see and the offset they produce.
        sideReadingsReported = true;
        Serial.printf("Side sensors: left=%s%u mm, right=%s%u mm -> offset %+.1f deg.\n",
                      leftSide.valid ? "" : "invalid ", unsigned(leftSide.millimeters),
                      rightSide.valid ? "" : "invalid ", unsigned(rightSide.millimeters),
                      sideAvoidDegrees);
      }
      if (lroundf(sideAvoidDegrees) != lroundf(wallAvoidDegrees) && Debug::kDebugMotion) {
        Serial.printf("Side wall centering: heading offset %+.1f deg.\n", sideAvoidDegrees);
      }
      wallAvoidDegrees = sideAvoidDegrees;

      // A front wall that comes into range limits the advance.
      // Not after one tile of encoder travel, which already decides the end of the advance.
      const float encoderTravelCm = motors.distanceCm();
      bool useLeft = false;
      if (MazeConfig::kAdvanceByWalls && advance.reference() != Reference::kFront &&
          !startsOnSlope && encoderTravelCm < encoderTargetCm &&
          selectFrontReference(left, vlx[vlxID::frontLeft].initialized, right,
                               vlx[vlxID::frontRight].initialized, useLeft)) {
        const AdvanceRange &front = useLeft ? left : right;
        wallSlot = useLeft ? vlxID::frontLeft : vlxID::frontRight;
        wallCm = front.centimeters();
        lastWallReadingMs = now;
        advance.useFrontReference(
            max(MazeConfig::kCenterFrontMm / 10.0f, wallCm - (encoderTargetCm - encoderTravelCm)));
        if (Debug::kDebugMotion)
          Serial.printf("Front wall acquired during the advance: %.1f cm.\n", wallCm);
      }

      const Reference trackedWall = advance.reference();
      AdvanceRange sample;
      if (trackedWall == Reference::kFront) {
        sample = wallSlot == vlxID::frontLeft ? left : right;
      } else if (trackedWall == Reference::kBack) {
        sample = readAdvanceRange(vlx[wallSlot]);
      }
      if (trackedWall != Reference::kEncoder) {
        if (sample.isReference()) {
          // Ignore readings that do not show forward progress; noise must not move the target.
          const float progressCm = trackedWall == Reference::kFront ? wallCm - sample.centimeters()
                                                                    : sample.centimeters() - wallCm;
          if (progressCm >= MazeConfig::kMinWallProgressCm) {
            wallCm = sample.centimeters();
            lastWallReadingMs = sample.sampleMs;
          }
        } else if (sample.valid && sample.millimeters > MazeConfig::kWallReferenceMaxMm) {
          advance.useEncoderReference();
          if (Debug::kDebugMotion) {
            Serial.printf("Wall reference at %u mm, beyond %u mm; using encoders.\n",
                          unsigned(sample.millimeters), unsigned(MazeConfig::kWallReferenceMaxMm));
          }
        }
      }
    }

    // One tile of encoder travel ends the advance even if a wall reading disagrees.
    if (advance.reference() != Reference::kEncoder && motors.distanceCm() >= encoderTargetCm) {
      advance.useEncoderReference();
      if (Debug::kDebugMotion)
        Serial.println("Encoder travel reached one tile; finishing by encoders.");
    }

    // Check the encoder target again after sensor I/O, before sending another PWM command.
    const bool validWall = millis() - lastWallReadingMs < MazeConfig::kWallReferenceLossMs;
    if (Debug::kDebugMotion && advance.reference() != Reference::kEncoder && !validWall) {
      Serial.println("Wall reference unavailable; using encoders.");
    }
    const float encoderCm =
        advance.reference() == Reference::kEncoder || !validWall ? motors.distanceCm() : 0.0f;
    remaining = advance.remainingCm(encoderCm, validWall, wallCm);
    if (advance.done(remaining))
      break;
    // Straighten for the end of the advance so the robot stops aligned with the grid.
    headingBiasDegrees_ =
        remaining > MazeConfig::kWallAvoidMinRemainingCm ? wallAvoidDegrees : 0.0f;
    if (controlDue && !driveStraight(advancePidTarget(remaining), true)) {
      motionInterrupted = true;
      break;
    }
    yield();
  }
  headingBiasDegrees_ = 0.0f;
  const bool onSlope = startsOnSlope || slope;
  slope = false;
  const float brakeTravelCm = motors.distanceCm();
  stop();
  const char *referenceName = advance.reference() == Reference::kFront  ? "front wall"
                              : advance.reference() == Reference::kBack ? "rear wall"
                                                                        : "encoders";
  if (result.status == AdvanceStatus::kTimedOut) {
    if (rampTimedOut) {
      Serial.println("Ramp traversal timed out.");
    } else {
      Serial.printf("Tile advance timed out: encoder travel=%.1f cm, remaining=%.1f cm, "
                    "reference=%s.\n",
                    brakeTravelCm, remaining, referenceName);
    }
    resetTicks();
    return result;
  }
  if (result.status == AdvanceStatus::kInterrupted && !motionInterrupted && !buttonPressed &&
      motors.health().hasFeedback()) {
    result.status = advance.completionStatus(remaining, brakeTravelCm);
  }
  if (result.status == AdvanceStatus::kCompleted && !onSlope)
    waitMs(Motion::kTileBrakeSettleMs);
  const float settledTravelCm = motors.distanceCm();
  if (result.status == AdvanceStatus::kCompleted && !onSlope && !blackTile &&
      settledTravelCm < kTileLength / 2.0f) {
    // A wall or obstacle short of the next tile: report it and return to the start tile.
    Serial.printf("Wall reached inside the tile after %.1f cm; returning.\n", settledTravelCm);
    result.status = moveDistanceCm(settledTravelCm, false) ? AdvanceStatus::kBlocked
                                                           : AdvanceStatus::kInterrupted;
    if (result.status == AdvanceStatus::kInterrupted)
      Serial.println("Return to the start tile incomplete.");
    resetTicks();
    return result;
  }
  float wheelTravelCm[MotorID::kCount];
  uint8_t usedEncoderMask = 0;
  for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel) {
    wheelTravelCm[wheel] = motors.motor[wheel].getTicks() * Geometry::kCmPerRisingTick;
    if (!motors.health().failed(wheel))
      usedEncoderMask |= 1u << wheel;
  }
  if (result.status != AdvanceStatus::kNoAdvance &&
      result.status != AdvanceStatus::kRampCompleted && !motionInterrupted &&
      !rampRealignmentPending_ && !blackTile && !buttonPressed && motors.health().hasFeedback())
    result.blackTileRetreat = handleFloorColor(true);
  if (blackTile)
    result.status = AdvanceStatus::kBlackTile;
  if (Debug::kDebugMotion && (result.status == AdvanceStatus::kCompleted ||
                              result.status == AdvanceStatus::kInterrupted)) {
    Serial.printf("Tile %s: encoder travel=%.2f cm, target=%.1f cm, at brake=%.2f cm, "
                  "remaining=%.2f cm, reference=%s.\n",
                  result.status == AdvanceStatus::kCompleted ? "completed" : "interrupted",
                  settledTravelCm, encoderTargetCm, brakeTravelCm, remaining, referenceName);
    Serial.printf("Encoder wheels (cm): FL=%.2f%s FR=%.2f%s BL=%.2f%s BR=%.2f%s.\n",
                  wheelTravelCm[MotorID::kFrontLeft],
                  usedEncoderMask & (1u << MotorID::kFrontLeft) ? "" : " excluded",
                  wheelTravelCm[MotorID::kFrontRight],
                  usedEncoderMask & (1u << MotorID::kFrontRight) ? "" : " excluded",
                  wheelTravelCm[MotorID::kBackLeft],
                  usedEncoderMask & (1u << MotorID::kBackLeft) ? "" : " excluded",
                  wheelTravelCm[MotorID::kBackRight],
                  usedEncoderMask & (1u << MotorID::kBackRight) ? "" : " excluded");
    if (Debug::kDebugMotion) {
      float headingDegrees = 0.0f;
      if (bno.tryReadHeading(headingDegrees)) {
        Serial.printf("Heading: target=%.1f deg, measured=%.1f deg, error=%.1f deg.\n", targetAngle,
                      headingDegrees, remainderf(targetAngle - headingDegrees, 360.0f));
      } else {
        Serial.println("Heading unavailable after advance.");
      }
    }
  }
  // No turn in place here: the next advance or turn corrects the heading while it moves.
  resetTicks();
  return result;
}

// Center while stopped before reading walls.
bool Robot::centerOnTile() {
  if (buttonPressed || !motors.health().hasFeedbackOnBothSides())
    return false;
  constexpr uint8_t frontSlots[] = {vlxID::frontLeft, vlxID::frontRight};
  constexpr uint8_t backSlots[] = {vlxID::backLeft, vlxID::backRight};
  RangeScan samples[VLX::kSlotCount];
  sampleRanges((1u << vlxID::frontLeft) | (1u << vlxID::frontRight) | (1u << vlxID::backLeft) |
                   (1u << vlxID::backRight),
               samples);
  if (buttonPressed)
    return false;

  // The farther front sensor defines the center, so it needs every installed front sensor.
  // The nearest front reading and the nearest rear reading give the clearance for the move.
  bool frontComplete = true;
  bool frontAnyInstalled = false;
  bool frontOpen = true;
  uint16_t frontFarMm = 0;
  uint16_t frontNearMm = UINT16_MAX;
  for (uint8_t slot : frontSlots) {
    if (!vlx[slot].initialized)
      continue;
    frontAnyInstalled = true;
    const RangeScan &sample = samples[slot];
    if (sample.hasDistance()) {
      frontFarMm = max(frontFarMm, sample.nearestMm);
      frontNearMm = min(frontNearMm, sample.nearestMm);
      frontOpen = false;
    } else {
      frontComplete = false;
      if (!sample.noEcho())
        frontOpen = false;
    }
  }
  bool backAnyInstalled = false;
  bool backOpen = true;
  uint16_t backNearMm = UINT16_MAX;
  for (uint8_t slot : backSlots) {
    if (!vlx[slot].initialized)
      continue;
    backAnyInstalled = true;
    const RangeScan &sample = samples[slot];
    if (sample.hasDistance()) {
      backNearMm = min(backNearMm, sample.nearestMm);
      backOpen = false;
    } else if (!sample.noEcho()) {
      backOpen = false;
    }
  }

  const bool nearFront =
      frontAnyInstalled && frontComplete && frontFarMm < MazeConfig::kFrontWallDistanceMm;
  const bool nearBack = backNearMm < MazeConfig::kBackWallDistanceMm;
  const int frontCorrectionMm = int(frontFarMm) - int(MazeConfig::kCenterFrontMm);
  const int backCorrectionMm = int(MazeConfig::kCenterBackMm) - int(backNearMm);
  if (nearFront && abs(frontCorrectionMm) <= MazeConfig::kCenterToleranceMm)
    return true;
  float correctionMm = 0.0f;
  if (nearFront && nearBack) {
    correctionMm = (frontCorrectionMm + backCorrectionMm) / 2.0f;
  } else if (nearFront) {
    correctionMm = frontCorrectionMm;
  } else if (nearBack) {
    correctionMm = backCorrectionMm;
  }
  if (fabsf(correctionMm) <= MazeConfig::kCenterToleranceMm)
    return true;

  const bool forward = correctionMm > 0.0f;
  const uint16_t leadingMm = forward ? frontNearMm : backNearMm;
  const bool leadingOpen = forward ? frontAnyInstalled && frontOpen : backAnyInstalled && backOpen;
  if (leadingMm == UINT16_MAX ? !leadingOpen
                              : leadingMm - fabsf(correctionMm) < MazeConfig::kFrontStopMm) {
    if (Debug::kDebugMotion)
      Serial.println("Centering skipped: no confirmed clearance for the move.");
    return true;
  }
  if (Debug::kDebugMotion)
    Serial.printf("Tile centering: %+.1f mm.\n", correctionMm);
  return moveDistanceCm(fabsf(correctionMm) / 10.0f, forward);
}

bool Robot::moveDistanceCm(float distanceCm, bool forward) {
  if (distanceCm <= 0.0f)
    return true;
  headingBiasDegrees_ = 0.0f;
  forward ? motors.setAhead() : motors.setBack();
  motors.inMotion = true;
  resetTicks();
  motors.consumeStall();
  const uint32_t startedMs = millis();
  const uint32_t timeoutMs = Motion::kDistanceMoveMarginMs +
                             static_cast<uint32_t>(distanceCm * 1000.0f / Motion::kMinSpeedCmS);
  uint32_t lastControlMs = startedMs - Control::kAdvanceControlPeriodMs;
  bool reachedTarget = false;
  while (!buttonPressed && motors.checkEncoderHealth() && millis() - startedMs < timeoutMs) {
    const float remainingCm = distanceCm - motors.distanceCm();
    if (remainingCm <= 0.0f) {
      reachedTarget = true;
      break;
    }
    if (motors.consumeStall()) {
      Serial.println("Short move stopped: wheels stalled.");
      break;
    }
    const uint32_t now = millis();
    if (now - lastControlMs < Control::kAdvanceControlPeriodMs) {
      yield();
      continue;
    }
    lastControlMs = now;
    if (!driveStraight(advancePidTarget(remainingCm), forward))
      break;
  }
  stop();
  resetTicks();
  return reachedTarget;
}
