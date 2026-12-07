#pragma once
#include <stdint.h>

namespace Comms {
constexpr uint32_t kUsbBaudRate = 115200;
constexpr uint32_t kI2cClockHz = 100000;
constexpr uint8_t kOledAddress = 0x3C;
constexpr uint32_t kButtonDebounceMs = 300;
// Lack of progress: the button must still be pressed after this to count.
constexpr uint32_t kButtonConfirmMs = 50;
// Holding the button this long after the restart reboots the Teensy.
constexpr uint32_t kRebootHoldMs = 500;
// Wait for the system reset to take effect.
constexpr uint32_t kRebootWaitMs = 500;
}

namespace Debug {
// Default for the routine diagnostics below. Override a category to isolate its logs.
constexpr bool kEnabled = false;
constexpr bool kDebugStartup = kEnabled;
constexpr bool kDebugDisplay = kEnabled;
constexpr bool kDebugSensors = true;
constexpr bool kDebugMotion = true;
constexpr bool kDebugWalls = kEnabled;
constexpr bool kDebugFloorColor = kEnabled;
// Exploration steps, coordinates and route decisions in Maze.cpp.
constexpr bool kDebugNavigation = true;
// PID telemetry can print on every control cycle.
constexpr bool kDebugPid = false;
}

namespace Startup {
// Settle after sensor and motor setup, then take the BNO heading reference.
constexpr uint32_t kSettleMs = 1000;
constexpr uint32_t kSettlePollMs = 10;
}

namespace Geometry {
constexpr float kPi = 3.14159265f;
constexpr float kWheelDiameterCm = 4.7f;
constexpr float kTrackWidthCm = 15.0f;

constexpr float kEncoderTicksPerMotorRev = 22.0f;
constexpr float kGearRatio = 30.0f;  // Motor revolutions per wheel revolution.

constexpr float kTicksPerWheelRev = kEncoderTicksPerMotorRev * kGearRatio;
// Apply the existing distance correction to the counts from channel A rising edges.
constexpr float kRisingTickDistanceScale = 0.94891377f;
constexpr float kCmPerRisingTick =
    (kPi * kWheelDiameterCm / kTicksPerWheelRev) * kRisingTickDistanceScale;
constexpr float kTileSizeCm = 30.0f;
}

namespace EncoderConfig {
// Judge progress only while a wheel is receiving meaningful power.
constexpr uint16_t kWatchPwm = 50;
// Use a longer progress window after each start.
constexpr uint32_t kInitialProgressWindowMs = 750;
constexpr uint32_t kProgressWindowMs = 350;
constexpr float kMinProgressCm = 0.2f;
// Consecutive windows before a whole side is excluded instead of reported as a stall.
constexpr uint8_t kSideLossWindows = 2;
} // namespace EncoderConfig

namespace Control {
constexpr float kPwmMax = 255.0f;
constexpr float kPwmFrequencyHz = 20000.0f;  // High frequency reduces audible motor whine.

// Wheel PID and speed sampling.
constexpr uint32_t kWheelPidPeriodMs = 20;
constexpr uint32_t kAdvanceControlPeriodMs = 10;
constexpr uint32_t kEncoderSpeedWindowMs = 40;
constexpr float kTurnPwmStepMax = 10.0f;
constexpr float toWheelPidTicks(float speedCmS) {
    return speedCmS * (kEncoderSpeedWindowMs / 1000.0f) / Geometry::kCmPerRisingTick;
}
// Incremental PID, see util/PID.h: here kp acts as the integral gain and kd as the proportional gain.
constexpr float kWheelKp = 1.0f;
constexpr float kWheelKi = 0.0f;
constexpr float kWheelKd = 1.35f;
constexpr float kHeadingCorrectionCmSPerDegree = 0.50f;
constexpr float kHeadingSlowdownPerDegree = 0.045f;
constexpr float kHeadingMaxCorrectionFraction = 0.60f;

// Ramp traversal, in cm/s so they keep their meaning with another wheel or encoder.
// Values match the tested tick values (20, 9, 15, 6) on the test robot.
constexpr float kRampUpSpeedCmS = 10.61f;
constexpr float kRampDownSpeedCmS = 4.78f;
constexpr float kRampUpCorrectionMaxCmS = 7.96f;
constexpr float kRampDownCorrectionMaxCmS = 3.18f;
// The same values in encoder ticks per kEncoderSpeedWindowMs, used by the ramp code.
constexpr float kRampUpSpeedTicks = toWheelPidTicks(kRampUpSpeedCmS);
constexpr float kRampDownSpeedTicks = toWheelPidTicks(kRampDownSpeedCmS);
constexpr float kRampUpCorrectionMax = toWheelPidTicks(kRampUpCorrectionMaxCmS);
constexpr float kRampDownCorrectionMax = toWheelPidTicks(kRampDownCorrectionMaxCmS);

// Ramp side-centering PID: the output is the speed difference between the two sides.
constexpr uint32_t kRampPidPeriodMs = 20;
constexpr float kRampUpKp = 0.2f;
constexpr float kRampUpKi = 0.01f;
constexpr float kRampUpKd = 0.1f;
constexpr float kRampDownKp = 0.15f;
constexpr float kRampDownKi = 0.0f;
constexpr float kRampDownKd = 0.03f;
}

namespace Motion {
constexpr float kTurnSpeedCmS = 8.0f;
constexpr float kTurnToleranceDegrees = 0.5f;
constexpr float kEncoderTurnToleranceDegrees = 2.0f;
// Initial estimates based on BNO measurements on the floor.
constexpr float kEncoderRightTurnScale = 0.65f;
constexpr float kEncoderLeftTurnScale = 0.85f;
constexpr float scaleEncoderTurn(float degrees) {
    return degrees * (degrees < 0.0f ? kEncoderLeftTurnScale : kEncoderRightTurnScale);
}
constexpr int kNoEncoderMinPwm = 55;
constexpr int kNoEncoderMaxPwm = 100;
// Open-loop turn PWM for a side without encoders; the BNO closes the loop.
constexpr float kOpenLoopTurnMinPwm = 80.0f;
constexpr float kOpenLoopTurnMaxPwm = 170.0f;
// One automatic retry of the remaining motion after a timeout with real progress.
constexpr float kTurnRetryMinProgressDegrees = 2.0f;
constexpr float kAdvanceRetryMinProgressCm = 1.0f;
constexpr uint32_t kStallRetryPauseMs = 150;
constexpr float kSingleSideSpeedCmS = 10.0f;
constexpr float kMaxAdvanceHeadingErrorDegrees = 22.0f;
constexpr float kSingleSideMaxHeadingErrorDegrees = 15.0f;
constexpr float kSingleSideCorrectionScale = 0.5f;
constexpr float kSlopeAdvanceReductionDivisor = 6.0f;
constexpr uint8_t kRampUpExitDistanceDivisor = 3;
constexpr uint8_t kRampDownExitDistanceDivisor = 2;
constexpr double kRampDownExitTileFraction = 0.8;
constexpr uint32_t kRampAlignmentRetryDelayMs = 100;
constexpr uint32_t kRampExitSettleMs = 100;
constexpr uint32_t kTurnTimeoutMs = 8000;
constexpr uint32_t kHalfTurnTimeoutMs = 2 * kTurnTimeoutMs;
constexpr float kHalfTurnMinDegrees = 175.0f;
constexpr float kTurnSpeedGain = 0.24f;
constexpr float kMinTurnSpeedCmS = 2.5f;
constexpr uint32_t kTurnSettleMs = 150;
constexpr float kSlopeAngleDegrees = 7.0f;
constexpr float kStartOnSlopeAngleDegrees = 15.0f;
constexpr float kCheckpointAngleToleranceDegrees = 10.0f;
constexpr float kMinSpeedCmS = 5.0f;
constexpr float kDecelGain = 3.0f;  // Speed = gain * remaining cm, slows near the goal
constexpr uint32_t kTileAdvanceTimeoutMs = 8000;
// Encoder stop tolerance: brake this close to the target so coasting does not overshoot it.
constexpr float kEncoderStopToleranceCm = 0.3f;
constexpr uint32_t kTileBrakeSettleMs = 150;
constexpr uint32_t kRampTimeoutMs = 12000;
constexpr uint32_t kDistanceMoveMarginMs = 2000;
}

namespace MazeConfig {
constexpr uint8_t kWhiteTileCost = 1;
constexpr uint8_t kBlueTileCost = 21;
constexpr uint8_t kRampTileCost = 7;
constexpr uint8_t kBlackTileCost = 100;
// Wall classification thresholds, relative to the robot's heading.
constexpr uint16_t kFrontWallDistanceMm = 180;
constexpr uint16_t kSideWallDistanceMm = 220;
constexpr uint16_t kBackWallDistanceMm = 180;

// Centering and usable wall reference distances, not wall classification.
constexpr uint16_t kWallReferenceMaxMm = 600;
// Temporary: advance by encoders only. Set true to restore advancing against front/rear walls.
constexpr bool kAdvanceByWalls = false;
constexpr uint16_t kWallReferenceMinMm = 10;
constexpr uint32_t kAdvanceRangePollMs = 25;
constexpr uint32_t kWallReferenceLossMs = 300;
// A wall reading is accepted only if it shows at least this much progress.
constexpr float kMinWallProgressCm = 0.3f;
// Lateral centering while advancing. The heading offset grows with the distance from the
// tile center: kWallAvoidDegreesPerMm per mm, up to kWallAvoidMaxDegrees.
// Positive headings turn clockwise (right).
constexpr float kWallAvoidDegreesPerMm = 0.3f;
// Keep below Motion::kSingleSideMaxHeadingErrorDegrees (15): a larger offset aborts an
// advance that has encoder feedback on one side only.
constexpr float kWallAvoidMaxDegrees = 10.0f;
// Side reading with the robot centered on the tile, measured on the robot.
constexpr uint16_t kSideWallCenterMm = 85;
// A side reading below this is this tile's wall for centering.
constexpr uint16_t kSideCenteringMaxMm = 220;
// With one side wall: steer away below kSideWallNearMm, toward it above kSideWallFarMm,
// and keep straight in between.
constexpr uint16_t kSideWallNearMm = 60;
constexpr uint16_t kSideWallFarMm = 110;
// With both side walls, steer when the readings differ by more than this.
constexpr uint16_t kSideCenterDeadbandMm = 15;
// Drop the offset for the last part of the advance so the robot ends straight.
constexpr float kWallAvoidMinRemainingCm = 8.0f;
constexpr uint16_t kFrontStopMm = 35;
constexpr uint16_t kCenterFrontMm = 100;
constexpr uint16_t kCenterBackMm = 75;
constexpr uint16_t kCenterToleranceMm = 5;
constexpr float kTravelSpeedCmS = 16.0f;
constexpr float kRampAngleDegrees = 18.0f;
constexpr bool kUseFloorColor = true;
constexpr float kLateralClearanceCm = 6.0f;
constexpr float kRampWallDistanceCm = 15.0f;
constexpr float kRampFrontDifferenceCm = 2.0f;
constexpr uint32_t kFloorColorSampleMs = 50;
constexpr uint32_t kBlackTileRetreatTimeoutMs = 4000;
constexpr float kBlackTileReturnToleranceCm = 1.0f;
constexpr uint32_t kBlueTileWaitMs = 5500;
}

namespace BnoConfig {
constexpr uint8_t kAddresses[] = {0x4A, 0x4B};
constexpr uint32_t kReportFreshnessMs = 250;
constexpr uint32_t kAdvanceReportFreshnessMs = 120;
constexpr uint32_t kSetupTimeoutMs = 1000;
constexpr uint32_t kReportPeriodUs = 10000;
// Poll period while waiting for the first report at setup.
constexpr uint32_t kSetupPollMs = 2;
}

namespace VlxConfig {
constexpr uint8_t kStartupAttempts = 2;
constexpr uint32_t kStartupRetryMs = 100;
constexpr uint16_t kRangePeriodMs = 40;  // The timing budget is 33 ms.
constexpr uint32_t kRangeFreshnessMs = 2 * kRangePeriodMs;
constexpr float kOutOfRangeCm = 819.0f;
// Wait after writing a new I2C address, before checking it.
constexpr uint32_t kAddressChangeMs = 10;
// Time a soft reset is held before release.
constexpr uint32_t kSoftResetHoldMs = 2;
// Boot time after releasing XSHUT or a soft reset.
constexpr uint32_t kBootMs = 15;
// Settle after pulling every XSHUT low, before sweeping the bus.
constexpr uint32_t kShutdownSettleMs = 10;
}

namespace KitConfig {
constexpr uint8_t kHarmedKits = 2;
constexpr uint8_t kStableKits = 1;
constexpr uint16_t kLeftCenterDegrees = 90;
constexpr uint16_t kLeftFeedDegrees = 50;
constexpr uint16_t kLeftReleaseDegrees = 10;
constexpr uint16_t kRightCenterDegrees = 90;
constexpr uint16_t kRightFeedDegrees = 133;
constexpr uint16_t kRightReleaseDegrees = 170;
constexpr uint16_t kWiggleDegrees = 6;
constexpr uint32_t kServoSettleMs = 200;
constexpr uint32_t kWiggleStepMs = 40;
constexpr uint8_t kVictimBlinkCycles = 5;
constexpr uint32_t kVictimBlinkMs = 500;
}

namespace TcsConfig {
constexpr uint8_t kRegEnable = 0x00;
constexpr uint8_t kRegAtime = 0x01;
constexpr uint8_t kRegControl = 0x0F;
constexpr uint8_t kRegId = 0x12;
constexpr uint8_t kRegStatus = 0x13;
constexpr uint8_t kRegCdata = 0x14;
// ID register values of the TCS34725 and TCS34727.
constexpr uint8_t kChipIdTcs34725 = 0x44;
constexpr uint8_t kChipIdTcs34727 = 0x4D;
// Enable register bits: PON powers the oscillator, AEN starts the RGBC conversions.
constexpr uint8_t kEnablePon = 0x01;
constexpr uint8_t kEnableAen = 0x02;
// Control register: 4x gain.
constexpr uint8_t kGain4x = 0x01;
// Oscillator warm-up after PON, before enabling the conversions.
constexpr uint32_t kPowerOnWaitMs = 3;
// Floor classification: a channel matches a reference within this many counts.
constexpr int kColorTolerance = 20;
// Calibrated blue: channel-to-clear ratios within this tolerance, in thousandths.
constexpr uint32_t kBlueRatioTolerancePermille = 12;
// Calibrated blue: clear channel at least this percent of the reference.
constexpr uint32_t kBlueMinimumClearPercent = 50;
// Calibration is rejected when two references are closer than this (squared RGB distance).
constexpr uint32_t kMinReferenceDistanceSquared = 16 * 16;
}
