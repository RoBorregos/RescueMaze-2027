#include "robot/Robot.h"

BlackTileRetreatResult Robot::handleFloorColor(bool atEnd) {
  if (!MazeConfig::kUseFloorColor || !tcs.isReady() || buttonPressed)
    return {};
  const uint32_t now = millis();
  if (!atEnd && now - lastFloorColorSampleMs_ < MazeConfig::kFloorColorSampleMs)
    return {};
  lastFloorColorSampleMs_ = now;
  const FloorTile tile = tcs.readTile();
  if (tile == FloorTile::kBlack) {
    stop();
    headingBiasDegrees_ = 0.0f; // Retreat along the grid heading.
    blackTile = true;
    if (Debug::kDebugFloorColor)
      Serial.println("Black tile detected.");
    BlackTileRetreatResult retreat;
    retreat.status = BlackTileRetreatStatus::kIncomplete;
    retreat.advancedCm = motors.distanceCm();
    const float minimumReturnCm = retreat.advancedCm - MazeConfig::kBlackTileReturnToleranceCm;
    resetTicks();
    const uint32_t retreatStartedMs = millis();
    while (retreat.advancedCm > 0.0f &&
           (retreat.retreatedCm == 0.0f || retreat.retreatedCm < minimumReturnCm) &&
           !buttonPressed && millis() - retreatStartedMs < MazeConfig::kBlackTileRetreatTimeoutMs &&
           motors.checkEncoderHealth() && motors.health().hasFeedbackOnBothSides()) {
      motors.setBack();
      const float remainingCm = retreat.advancedCm - retreat.retreatedCm;
      if (!driveStraight(advancePidTarget(remainingCm), false))
        break;
      retreat.retreatedCm = motors.distanceCm();
    }
    stop();
    retreat.retreatedCm = motors.distanceCm();
    if (!buttonPressed && motors.health().hasFeedbackOnBothSides() && retreat.retreatedCm > 0.0f &&
        retreat.retreatedCm >= minimumReturnCm) {
      retreat.status = BlackTileRetreatStatus::kReturned;
    } else {
      Serial.println("Black tile retreat incomplete.");
    }
    resetTicks();
    return retreat;
  } else if (tile == FloorTile::kBlue && atEnd) {
    if (Debug::kDebugFloorColor)
      Serial.println("Blue tile detected.");
    blueTile = true;
    waitMs(MazeConfig::kBlueTileWaitMs);
  } else if (tile == FloorTile::kCheckpoint && atEnd) {
    checkpoint = true;
    if (Debug::kDebugFloorColor)
      Serial.println("Checkpoint tile detected.");
  }
  return {};
}
