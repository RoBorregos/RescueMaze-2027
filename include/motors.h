#pragma once
#include "BNO.h"
#include "EncoderHealth.h"
#include "TileAdvance.h"
#include "PID.h"
#include "config.h"
#include "TCS.h"
#include "VLX.h"
#include "motor.h"
#include <Arduino.h>

constexpr float kTileLength = Geometry::kTileSizeCm;
constexpr uint8_t rulet[4][4] = {
    {0, 1, 2, 3}, {3, 0, 1, 2}, {2, 3, 0, 1}, {1, 2, 3, 0}};
constexpr float targetDistances[] = {MazeConfig::kCenterFrontMm / 10.0f,
                                     kTileLength + MazeConfig::kCenterFrontMm / 10.0f};
constexpr float targetDistancesB[] = {MazeConfig::kCenterBackMm / 10.0f,
                                      kTileLength + MazeConfig::kCenterBackMm / 10.0f};

namespace rampID {
constexpr uint8_t kUp = 1;
constexpr uint8_t kDown = 2;
constexpr uint8_t kNone = 0;
} // namespace rampID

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

class motors {
private:
  float targetAngle = 0;
  static constexpr unsigned long delayTime = 350;
  PID myPID[4];
  EncoderHealth encoderHealth_;
  bool checkEncoderHealth();
  float estimatedHeading_ = 0.0f;
  float encoderTurnDegrees(const int *startTicks);
  uint32_t lastFloorColorSampleMs_ = 0;
  // vlx
  static constexpr float maxVlxDistance = MazeConfig::kWallReferenceMaxMm / 10.0f;
  static constexpr uint8_t brakingDis = 5;
  static constexpr uint16_t kObstacleDistanceMm = kTileLength * 10 + MazeConfig::kObstacleDistanceMarginMm;
  // wheels
  static constexpr float kTicsPerTile = kTileLength / Geometry::kCmPerRisingTick;
  // Speeds constants
  static constexpr float kMinSpeedForward = Control::toWheelPidTicks(Motion::kMinSpeedCmS);
  static constexpr float kMaxSpeedForward = Control::toWheelPidTicks(MazeConfig::kTravelSpeedCmS);
  static constexpr uint16_t kSpeedRampUp = 20;
  static constexpr uint16_t kSpeedRampDown = 9;
  // ramp
  PID rampUpPID;
  PID rampDownPID;
  PID headingPID_;
  double lastHeadingCorrection_ = 0.0;
  bool slope = false;
  static constexpr float kMinRampOrientation = MazeConfig::kRampAngleDegrees;
  // control Walls
  float changeAngle = 0;
  static constexpr uint8_t maxChangeAngle = Motion::kWallCorrectionMaxDegrees;
  // PID movement constants
  static constexpr float kP_mov = Control::kWheelKp;
  static constexpr float kI_mov = Control::kWheelKi;
  static constexpr float kD_mov = Control::kWheelKd;
  static constexpr uint32_t movTime = Control::kWheelPidPeriodMs;
  // ramp down constants
  static constexpr float kP_RampDown = 0.15;
  static constexpr float kI_RampDown = 0.00;
  static constexpr float kD_RampDown = 0.03;
  static constexpr uint8_t rampTime = 20;
  // ramp Up constants
  static constexpr float kP_RampUp = 0.2;
  static constexpr float kI_RampUp = 0.01;
  static constexpr float kD_RampUp = 0.1;
  // movement
  bool limitColition = false;
  bool rampRealignmentPending_ = false;
  class MotionDeadline;
  enum class RampResult { kHandled, kInterrupted, kTimedOut };
  bool detectRamp();
  RampResult ramp(const MotionDeadline &deadline);
  bool moveDistance(uint8_t targetDistanceCm, bool forward, const MotionDeadline *deadline);
  bool rotate(float headingDegrees, TurnFeedback feedback, const MotionDeadline *deadline);

public:
  BNO bno;
  TCS tcs_;
  VLX vlx[VLX::kSlotCount];
  Motor motor[4];
  // public variables
  bool sameOrientation = false;
  unsigned long buttonTime = millis();
  bool inMotion = false;
  bool blackTile = false;
  bool blueTile = false;
  bool checkpoint = false;
  bool buttonPressed = false;
  uint8_t rampState = rampID::kNone;
  motors(); // constructor
  // Motor speed control
  void setupMotors();
  void PID_Wheel(float, int);
  void PID_AllWheels(float);
  bool pidEncoders(float speedReference, bool forward);
  void setSpeed(uint16_t);
  // set movement
  void setahead();
  void setback();
  void setleft();
  void setright();
  void setleftTraslation();
  void setrightTraslation();
  void stop();
  // movements
  AdvanceResult ahead();
  void back();
  bool left();
  bool right();
  bool rotate(float headingDegrees, TurnFeedback feedback = TurnFeedback::kAutomatic);
  bool rotateByEncoders(float degrees);
  bool moveDistance(uint8_t targetDistanceCm, bool forward);
  // setups
  // Reset the chassis heading and the sensor reference together.
  void resetOrientation();
  // sensors
  BlackTileRetreatResult checkTileColor(bool atEnd = false);
  float nearWall();
  bool passObstacle();
  WallReading readWall(uint8_t direction);
  // gets
  float getCurrentDistanceCm();
  double getAverageTicks();
  double getTicsSpeed();
  // logic
  void alignAtCheckpoint();
  float findNearest(float, const float[], uint8_t, bool);
  void resetTics();
  bool hasEncoderFeedback(uint8_t wheel) const {
    return wheel < MotorID::kCount && !encoderHealth_.failed(wheel);
  }
  // ramp
  bool rampInFront();
  bool isRampRealignmentPending() const { return rampRealignmentPending_; }
  // Timing and diagnostics
  void wait(unsigned long);
  void printSpeeds();
};
