#include "Interrupts.h"
#include "robot/Robot.h"
#include "Pins_ID.h"
#include "RobotStartup.h"
#include "maze/Maze.h"
#include "config.h"
#include "hardware/display.h"
#include <Arduino.h>

namespace {
Maze navigation;
}

void setup() {
  Serial.begin(Comms::kUsbBaudRate);
  RobotStartup::begin(robot);
  // Take the heading reference after the BNO settles to avoid an unstable initial orientation.
  const uint32_t settleStartedMs = millis();
  while (millis() - settleStartedMs < Startup::kSettleMs) {
    float headingDegrees = 0.0f;
    robot.bno.tryReadHeading(headingDegrees);
    delay(Startup::kSettlePollMs);
  }
  robot.resetOrientation();

  if (Pins::checkpointPin != Pins::kUnassignedPin) {
    pinMode(Pins::checkpointPin, INPUT_PULLDOWN);
  }
  attachInterrupt(digitalPinToInterrupt(Pins::encoder[MotorID::kFrontLeft]),
                  Interrupts::frontLeftEncoder, RISING);
  attachInterrupt(digitalPinToInterrupt(Pins::encoder[MotorID::kFrontRight]),
                  Interrupts::frontRightEncoder, RISING);
  attachInterrupt(digitalPinToInterrupt(Pins::encoder[MotorID::kBackLeft]),
                  Interrupts::backLeftEncoder, RISING);
  attachInterrupt(digitalPinToInterrupt(Pins::encoder[MotorID::kBackRight]),
                  Interrupts::backRightEncoder, RISING);

  if (Debug::kDebugStartup)
    Serial.println("=== RoboCup Rescue Maze ===");
  Display::print("READY");
}

void loop() { navigation.explore(); }
