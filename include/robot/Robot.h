#pragma once
#include "hardware/BNO.h"
#include "robot/Chassis.h"
#include "robot/TileAdvance.h"
#include "util/PID.h"
#include "config.h"
#include "hardware/TCS.h"
#include "hardware/VLX.h"
#include <Arduino.h>

class MotionDeadline;

constexpr float kTileLength = Geometry::kTileSizeCm;
// Robot side (0 front, 1 right, 2 back, 3 left) that faces each map direction, by heading.
constexpr uint8_t kRelativeSide[4][4] = {
    {0, 1, 2, 3}, {3, 0, 1, 2}, {2, 3, 0, 1}, {1, 2, 3, 0}};

enum class RampState : uint8_t { kNone, kUp, kDown };

enum class TurnFeedback { kAutomatic, kBnoOnly, kEncodersOnly };

enum class BlackTileRetreatStatus { kNotDetected, kReturned, kIncomplete };

struct BlackTileRetreatResult {
  BlackTileRetreatStatus status = BlackTileRetreatStatus::kNotDetected;
  // Distances are encoder estimates. The status describes only the black-tile event.
  float advancedCm = 0.0f;
  float retreatedCm = 0.0f;
};

struct AdvanceResult {
  AdvanceStatus status = AdvanceStatus::kInterrupted;
  BlackTileRetreatResult blackTileRetreat;
};

// Nearest distance and no-echo count from a short burst of samples on one VLX.
struct RangeScan {
  static constexpr uint8_t kSamples = 2;
  uint16_t nearestMm = UINT16_MAX;
  uint8_t remaining = 0;
  uint8_t misses = 0;
  bool discard = true;
  bool hasDistance() const { return nearestMm != UINT16_MAX; }
  bool noEcho() const { return misses == kSamples; }
};

class Robot {
private:
  float targetAngle = 0;
  // Temporary offset added to targetAngle while advancing, to steer toward the tile center.
  float headingBiasDegrees_ = 0.0f;
  float estimatedHeading_ = 0.0f;
  // Set once per advance when it continues without a BNO heading.
  bool headingFallbackReported_ = false;
  // Encoder heading estimate used while the BNO is unavailable: heading and wheel counts
  // at the last BNO reading, or at the start of the move.
  float headingAnchorDegrees_ = 0.0f;
  int headingAnchorTicks_[MotorID::kCount] = {};
  bool headingAnchorSet_ = false;
  uint32_t lastFloorColorSampleMs_ = 0;
  static constexpr float kTicksPerTile = kTileLength / Geometry::kCmPerRisingTick;
  // ramp
  PID rampUpPID;
  PID rampDownPID;
  bool slope = false;
  static constexpr float kMinRampOrientation = MazeConfig::kRampAngleDegrees;
  // movement
  bool rampRealignmentPending_ = false;
  enum class RampResult { kHandled, kInterrupted, kTimedOut };
  bool detectRamp();
  RampResult ramp(const MotionDeadline &deadline);
  bool moveDistance(uint8_t targetDistanceCm, bool forward, const MotionDeadline *deadline);
  bool rotate(float headingDegrees, TurnFeedback feedback, const MotionDeadline *deadline);
  // Drive straight at speedReference while holding targetAngle + headingBiasDegrees_.
  bool driveStraight(float speedReference, bool forward);
  // Short encoder move with deceleration, for centering and returning from a blocked tile.
  bool moveDistanceCm(float distanceCm, bool forward);
  void sampleRanges(uint8_t slotMask, RangeScan (&samples)[VLX::kSlotCount]);
  // Waits durationMs; returns false as soon as the lack-of-progress button is pressed.
  bool waitMs(uint32_t durationMs);

public:
  Chassis chassis;
  BNO bno;
  TCS tcs;
  VLX vlx[VLX::kSlotCount];
  // Lack-of-progress button state, written by its interrupt.
  unsigned long buttonTime = millis();
  bool buttonPressed = false;
  // Floor events of the last advance, read and cleared by the maze.
  bool blackTile = false;
  bool blueTile = false;
  bool checkpoint = false;
  RampState rampState = RampState::kNone;
  Robot();
  void setupMotors();
  void stop();
  // Clears the wheel travel and the encoder heading anchor.
  void resetTicks();
  // movements
  AdvanceResult advanceTile();
  bool left();
  bool right();
  bool rotate(float headingDegrees, TurnFeedback feedback = TurnFeedback::kAutomatic);
  // Keep this heading as the target without turning in place; the next advance steers to it.
  void holdHeading(float headingDegrees);
  bool moveDistance(uint8_t targetDistanceCm, bool forward);
  // Reset the chassis heading and the sensor reference together.
  void resetOrientation();
  // sensors
  BlackTileRetreatResult handleFloorColor(bool atEnd = false);
  WallReading readWall(uint8_t direction);
  void scanWalls(uint8_t directions, WallReading (&readings)[4]);
  // Move along the robot axis so the front or rear wall sits at the tile-center distance.
  bool centerOnTile();
  void alignAtCheckpoint();
  bool isRampRealignmentPending() const { return rampRealignmentPending_; }
};


// The single robot instance shared by the maze, startup and the interrupts.
extern Robot robot;
