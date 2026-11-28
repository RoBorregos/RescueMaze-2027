#include "Encoder.h"
#include "Pins_ID.h"
#include "RobotStartup.h"
#include "config.h"
#include "display.h"
#include <Arduino.h>

void setup() {
  Serial.begin(Comms::kUsbBaudRate);
  RobotStartup::begin(robot);
  delay(Startup::kSettleMs);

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

  if (Debug::kDebugStartup) Serial.println("=== RoboCup Rescue Maze ===");
  Display::print("READY");
}

void loop() {}
