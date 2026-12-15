#pragma once

#include "config.h"
#include <Arduino.h>

// Decisions taken from VLX readings while advancing. No sensor access here: every function
// works on readings already taken, so it can be tested without the robot.
namespace WallGeometry {

inline bool isWallReferenceRange(uint16_t millimeters) {
  return millimeters >= MazeConfig::kWallReferenceMinMm &&
         millimeters <= MazeConfig::kWallReferenceMaxMm;
}

// One VLX reading taken during an advance.
struct AdvanceRange {
  uint16_t millimeters = 0;
  uint32_t sampleMs = 0;
  bool valid = false;

  bool isReference() const { return valid && isWallReferenceRange(millimeters); }
  bool isTooClose() const { return valid && millimeters <= MazeConfig::kFrontStopMm; }
  float centimeters() const { return millimeters / 10.0f; }
};

// Millimeters the robot must move away from one side wall to reach the tile center:
// positive when too close, negative when too far, 0 inside the deadband.
inline int sideCenteringErrorMm(uint16_t millimeters) {
  if (millimeters >= MazeConfig::kSideWallNearMm && millimeters <= MazeConfig::kSideWallFarMm)
    return 0;
  return int(MazeConfig::kSideWallCenterMm) - int(millimeters);
}

// Heading offset that moves the robot toward the tile center (positive turns right).
inline float wallAvoidHeadingDegrees(const AdvanceRange &left, const AdvanceRange &right) {
  const bool leftWall = left.valid && left.millimeters < MazeConfig::kSideCenteringMaxMm;
  const bool rightWall = right.valid && right.millimeters < MazeConfig::kSideCenteringMaxMm;
  // Lateral error in mm; positive means the center is to the right.
  int errorMm = 0;
  if (leftWall && rightWall) {
    const int differenceMm = int(right.millimeters) - int(left.millimeters);
    if (abs(differenceMm) > MazeConfig::kSideCenterDeadbandMm)
      errorMm = differenceMm / 2;
  } else if (leftWall) {
    errorMm = sideCenteringErrorMm(left.millimeters); // Too close on the left: turn right.
  } else if (rightWall) {
    errorMm = -sideCenteringErrorMm(right.millimeters); // Too close on the right: turn left.
  }
  return constrain(errorMm * MazeConfig::kWallAvoidDegreesPerMm, -MazeConfig::kWallAvoidMaxDegrees,
                   MazeConfig::kWallAvoidMaxDegrees);
}

// The two front sensors sit at different depths and the farther one defines the tile center.
// Require every installed front sensor, so the nearer one is never taken as the reference.
inline bool selectFrontReference(const AdvanceRange &left, bool leftInstalled,
                                 const AdvanceRange &right, bool rightInstalled, bool &useLeft) {
  if (!leftInstalled && !rightInstalled)
    return false;
  if ((leftInstalled && !left.isReference()) || (rightInstalled && !right.isReference()))
    return false;
  useLeft = leftInstalled && (!rightInstalled || left.millimeters >= right.millimeters);
  return true;
}

} // namespace WallGeometry
